package first.robot;

import static first.robot.subsystems.shooter.ShooterConstants.flightTimeTable;

import first.robot.subsystems.drive.Drive;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Works out where to aim so that a ball shot from a moving robot still lands in the hub.
 *
 * <p>A moving robot throws the ball along with it. At 1 m/s to the left with 1 second in the air,
 * the ball lands 1 m too far left. So we aim 1 m to the right of the hub, and it lands in the
 * middle. That spot is called the aim point: {@code hub - velocity * flightTime}.
 *
 * <p>When the robot stands still, the aim point is the hub, so the same code works for every shot.
 */
public final class MovingShot {
  private MovingShot() {}

  /** Returns how far away the shot should be made for, in meters. Use it in the shot tables. */
  public static double getDistance(Drive drive) {
    return getAimPoint(drive).getDistance(drive.getPose().getTranslation());
  }

  /** Returns the direction the robot has to face. */
  public static Rotation2d getHeading(Drive drive) {
    Translation2d toAim = getAimPoint(drive).minus(drive.getPose().getTranslation());
    return new Rotation2d(Math.atan2(toAim.getY(), toAim.getX()));
  }

  private static Translation2d getAimPoint(Drive drive) {
    Pose2d robot = drive.getPose();
    ChassisVelocities velocity = drive.getChassisVelocities().toFieldRelative(robot.getRotation());
    return getAimPoint(
        FieldConstants.getHub(),
        robot.getTranslation(),
        new Translation2d(velocity.vx, velocity.vy));
  }

  /**
   * @param velocity How fast the robot moves, relative to the field.
   */
  static Translation2d getAimPoint(Translation2d hub, Translation2d robot, Translation2d velocity) {
    // The flight time depends on the distance to the aim point, and the aim point depends on the
    // flight time. So start with a guess and repeat. It settles after a few rounds.
    Translation2d aimPoint = hub;
    for (int i = 0; i < 5; i++) {
      double flightTime = flightTimeTable.get(aimPoint.getDistance(robot));
      aimPoint = hub.minus(velocity.times(flightTime));
    }
    return aimPoint;
  }
}
