package first.robot.commands;

import first.robot.Constants;
import first.robot.FieldConstants;
import first.robot.MovingShot;
import first.robot.subsystems.drive.Drive;
import java.util.Arrays;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Drives through a list of points and stops at the last one.
 *
 * <p>There is no planned path and no timer. Every loop it asks "where am I, where is the point?"
 * and picks its direction from there. So if the robot gets bumped, or the cameras correct its
 * position, it just carries on from the new place.
 *
 * <p>It can't see obstacles. To get around something, add a point next to it.
 *
 * <p>Each loop has three steps:
 *
 * <ol>
 *   <li>Pick a speed that still leaves enough room to brake ({@link #brakingSpeed}).
 *   <li>Point that speed at a spot a bit ahead on the line to the target ({@link #carrot}). This is
 *       the velocity we want.
 *   <li>Move the velocity we're asking for toward it, but only as fast as the robot can accelerate.
 *       This is what makes starts, stops and corners smooth.
 * </ol>
 */
public class DriveToPoint extends Command {
  /**
   * A point to drive to.
   *
   * @param pose Where to go, as a blue position. It's turned around for red by itself.
   * @param maxSpeed The fastest the robot may go on the way there, in m/s.
   * @param aimAtHub Ignore the angle in the pose, and keep aiming at the hub on the way there.
   */
  public record Waypoint(Pose2d pose, double maxSpeed, boolean aimAtHub) {
    public Waypoint(Pose2d pose, double maxSpeed) {
      this(pose, maxSpeed, false);
    }
  }

  // Same limits as the 2026 paths. MEASURE: raise them once the robot follows well.
  private static final double MAX_SPEED = 2.35; // m/s
  private static final double MAX_ACCELERATION = 2.35; // m/s^2
  private static final double MAX_TURN_SPEED = 2.0 * Math.PI; // rad/s
  private static final double MAX_TURN_ACCELERATION = 4.0 * Math.PI; // rad/s^2

  // Plan to use only part of the acceleration, so there's some left to fix mistakes
  private static final double ACCELERATION_MARGIN = 0.8;

  // Corners get more margin, because the wheels need a moment to turn to the new direction.
  // MEASURE:
  // lower it if the robot swings wide.
  private static final double CORNER_MARGIN = 0.5;

  // MEASURE: m/s of speed for each meter that's left, used very close to the target. Raise it if
  // the robot creeps in slowly, lower it if it wiggles at the end.
  private static final double DRIVE_KP = 4.0;
  private static final double TURN_KP = 5.0;

  // Points in the middle of the list count as reached this far away, so the robot rounds the corner
  private static final double NORMAL_CORNER_RADIUS = 0.3; // m

  // How far ahead on the line the robot aims. Smaller gets back on the line faster, but too small
  // makes it weave.
  private static final double LOOKAHEAD = 0.5; // m

  // The last point counts as reached when all of these are true
  private static final double POSITION_TOLERANCE = 0.05; // m
  private static final double ANGLE_TOLERANCE = Math.toRadians(3.0);
  private static final double SPEED_TOLERANCE = 0.15; // m/s

  private final Drive drive;
  private final double maxAcceleration;
  private final double cornerRadius;
  private final List<Waypoint> waypoints;

  private List<Pose2d> targets = List.of();
  private int index = 0;
  private Translation2d lineStart = Translation2d.ZERO; // Where the line to the target starts
  private Translation2d velocity = Translation2d.ZERO; // What we ask for, relative to the field
  private double turnVelocity = 0.0;
  private Rotation2d lastHubHeading = null; // Null while we aren't aiming at the hub

  /**
   * Drives at the normal speed.
   *
   * @param bluePoses Where to go, as blue positions. They're turned around for red by themselves.
   */
  public DriveToPoint(Drive drive, Pose2d... bluePoses) {
    this(
        drive,
        MAX_ACCELERATION,
        NORMAL_CORNER_RADIUS,
        Arrays.stream(bluePoses).map(pose -> new Waypoint(pose, MAX_SPEED)).toList());
  }

  /**
   * Drives with a different speed for every point.
   *
   * @param maxAcceleration In m/s^2.
   * @param cornerRadius How far before a point the robot starts turning for the next one, in
   *     meters. Bigger is faster, but cuts more of the corner.
   */
  public DriveToPoint(
      Drive drive, double maxAcceleration, double cornerRadius, List<Waypoint> waypoints) {
    this.drive = drive;
    this.maxAcceleration = maxAcceleration;
    this.cornerRadius = cornerRadius;
    this.waypoints = List.copyOf(waypoints);
    addRequirements(drive);
  }

  @Override
  public void initialize() {
    // Done here and not in the constructor, because the alliance isn't known when the code starts
    targets = waypoints.stream().map(point -> FieldConstants.forAlliance(point.pose())).toList();
    index = 0;
    lastHubHeading = null;
    lineStart = drive.getPose().getTranslation();

    // Start from the speed the robot already has, so nothing jerks
    ChassisVelocities measured = drive.getChassisVelocities().toFieldRelative(drive.getRotation());
    velocity = new Translation2d(measured.vx, measured.vy);
    turnVelocity = measured.omega;
    Logger.recordOutput("DriveToPoint/Points", targets.toArray(new Pose2d[0]));
  }

  @Override
  public void execute() {
    Pose2d robot = drive.getPose();
    if (!isLastPoint() && distanceTo(targets.get(index), robot) < cornerRadius) {
      lineStart = targets.get(index).getTranslation();
      index++;
    }
    Pose2d target = targets.get(index);
    double distance = distanceTo(target, robot);

    // Driving: how fast can we go, and in which direction?
    double acceleration = maxAcceleration * ACCELERATION_MARGIN;
    double speed = brakingSpeed(distance, acceleration, DRIVE_KP);
    if (!isLastPoint()) {
      // No need to stop here, only to slow down enough for the corner
      Translation2d next = targets.get(index + 1).getTranslation().minus(target.getTranslation());
      double corner = cornerSpeed(target.getTranslation().minus(lineStart), next);
      double room = Math.max(0.0, distance - cornerRadius);
      speed = Math.sqrt(corner * corner + 2.0 * acceleration * room);
    }
    speed = Math.min(speed, waypoints.get(index).maxSpeed());
    Translation2d aim = carrot(lineStart, target.getTranslation(), robot.getTranslation());
    Translation2d toAim = aim.minus(robot.getTranslation());
    if (toAim.getNorm() > 1e-6) {
      velocity = accelerate(velocity, toAim.div(toAim.getNorm()), speed);
    }

    // Turning: the same idea, with an angle instead of a distance
    double angleError = getWantedRotation().minus(robot.getRotation()).getRadians();
    double wantedTurn =
        Math.min(
            brakingSpeed(
                Math.abs(angleError), MAX_TURN_ACCELERATION * ACCELERATION_MARGIN, TURN_KP),
            MAX_TURN_SPEED);
    double maxTurnChange = MAX_TURN_ACCELERATION * Constants.loopPeriodSecs;
    turnVelocity +=
        Math.clamp(
            Math.copySign(wantedTurn, angleError) + getHubTurnSpeed() - turnVelocity,
            -maxTurnChange,
            maxTurnChange);

    drive.runVelocity(
        new ChassisVelocities(velocity.getX(), velocity.getY(), turnVelocity)
            .toRobotRelative(robot.getRotation()));

    Logger.recordOutput("DriveToPoint/Target", target);
    Logger.recordOutput("DriveToPoint/DistanceMeters", distance);
    Logger.recordOutput("DriveToPoint/WantedSpeed", speed);
  }

  @Override
  public boolean isFinished() {
    Pose2d robot = drive.getPose();
    Pose2d target = targets.get(index);
    double angleError = getWantedRotation().minus(robot.getRotation()).getRadians();
    return isLastPoint()
        && distanceTo(target, robot) < POSITION_TOLERANCE
        && Math.abs(angleError) < ANGLE_TOLERANCE
        && velocity.getNorm() < SPEED_TOLERANCE;
  }

  @Override
  public void end(boolean interrupted) {
    drive.stop();
  }

  /** Returns which point in the list the robot is driving to, starting at 0. */
  public int getIndex() {
    return index;
  }

  private Rotation2d getWantedRotation() {
    return waypoints.get(index).aimAtHub()
        ? MovingShot.getHeading(drive)
        : targets.get(index).getRotation();
  }

  /**
   * Returns how fast the direction to the hub changes, in rad/s. Driving past the hub, the robot
   * has to keep turning. Without this it would only start once it's already pointing wrong, so it
   * would always be a bit behind.
   */
  private double getHubTurnSpeed() {
    if (!waypoints.get(index).aimAtHub()) {
      lastHubHeading = null;
      return 0.0;
    }
    Rotation2d heading = MovingShot.getHeading(drive);
    double change = lastHubHeading == null ? 0.0 : heading.minus(lastHubHeading).getRadians();
    lastHubHeading = heading;
    return change / Constants.loopPeriodSecs;
  }

  private boolean isLastPoint() {
    return index == targets.size() - 1;
  }

  private static double distanceTo(Pose2d target, Pose2d robot) {
    return target.getTranslation().getDistance(robot.getTranslation());
  }

  /**
   * Returns the spot to aim at: a bit ahead of the robot on the line, or the end if that's closer.
   *
   * <p>Aiming at the end the whole time also gets there, but a robot that's off to the side only
   * drifts back slowly. Inside the trench that's too late.
   */
  static Translation2d carrot(Translation2d start, Translation2d end, Translation2d robot) {
    Translation2d line = end.minus(start);
    double length = line.getNorm();
    if (length < 1e-6) {
      return end;
    }
    Translation2d direction = line.div(length);
    // The dot product is how far along the line the robot is
    double along = Math.max(0.0, robot.minus(start).dot(direction));
    return along + LOOKAHEAD >= length ? end : start.plus(direction.times(along + LOOKAHEAD));
  }

  /**
   * Returns the fastest speed that can still stop in the distance that's left.
   *
   * <p>From physics, v² = 2ad, so v = √(2ad). But that curve is infinitely steep at d = 0, which
   * would make the robot shake at the target. So the last bit is a straight line, v = kP * d. The
   * two are lined up so that they meet with the same speed and the same slope.
   */
  static double brakingSpeed(double distance, double acceleration, double kP) {
    double switchDistance = acceleration / (kP * kP);
    return distance < switchDistance
        ? kP * distance
        : Math.sqrt(2.0 * acceleration * (distance - switchDistance / 2.0));
  }

  /**
   * Returns the velocity to ask for next: as close to the wanted one as we can get in one loop.
   *
   * <p>The tires can only push so hard. Stopping sideways motion comes first, and speeding up or
   * slowing down gets what's left. Without that order, the robot speeds up out of a corner while
   * it's still sliding wide.
   */
  private Translation2d accelerate(Translation2d velocity, Translation2d direction, double speed) {
    double maxChange = maxAcceleration * Constants.loopPeriodSecs;
    double forward = velocity.dot(direction);
    Translation2d sideways = velocity.minus(direction.times(forward));

    double sidewaysChange = Math.min(sideways.getNorm(), maxChange);
    if (sidewaysChange > 1e-9) {
      sideways = sideways.times(1.0 - sidewaysChange / sideways.getNorm());
    }
    // The two are at right angles, so Pythagoras gives what's left
    double left = Math.sqrt(maxChange * maxChange - sidewaysChange * sidewaysChange);
    forward += Math.clamp(speed - forward, -left, left);
    return direction.times(forward).plus(sideways);
  }

  /**
   * Returns how fast we can go around a corner without swinging wide.
   *
   * <p>In a corner of angle θ, v * sin(θ) of the speed turns into sideways motion. Stopping it
   * takes (v * sin(θ))² / 2a meters, and starting the turn early gives r * sin(θ) meters of room.
   * Setting those equal gives v = √(2ar / sin(θ)). Going straight has no limit.
   */
  private double cornerSpeed(Translation2d in, Translation2d out) {
    double turn = Math.abs(angleOf(out).minus(angleOf(in)).getRadians());
    double sin = turn < Math.PI / 2.0 ? Math.sin(turn) : 1.0; // Past 90° all of it has to stop
    double limit =
        Math.sqrt(2.0 * maxAcceleration * CORNER_MARGIN * cornerRadius / Math.max(sin, 1e-6));
    return Math.min(limit, waypoints.get(index + 1).maxSpeed());
  }

  private static Rotation2d angleOf(Translation2d vector) {
    return vector.getAngle().orElse(Rotation2d.ZERO);
  }
}
