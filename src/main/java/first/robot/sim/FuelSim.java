package first.robot.sim;

import first.robot.FieldConstants;
import java.util.ArrayList;
import java.util.Iterator;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Pretend fuel (the 2026 balls), so the simulation shows picking up, shooting and scoring. It never
 * runs on the real robot.
 *
 * <p>It's simple on purpose. Balls don't hit each other, the robot or the walls, and the intake
 * never misses. So a shot that misses here is worth looking into, but a shot that scores here still
 * has to be tested for real.
 */
public class FuelSim {
  private static final double GRAVITY = 9.81; // m/s^2
  private static final double BALL_RADIUS = 0.075; // Meters

  // The 2026 field. Balls start in a box in the middle.
  private static final double BOX_LENGTH = 1.83;
  private static final double BOX_WIDTH = 5.23;
  private static final double BALL_SPACING = 0.152;
  private static final double FIELD_HALF_LENGTH = 8.27;
  private static final double FIELD_HALF_WIDTH = 4.035;
  private static final double HUB_HEIGHT = 1.83; // Top edge of the opening
  private static final double HUB_RADIUS = 0.53 - BALL_RADIUS; // So the whole ball fits

  // The intake's reach, in meters from the middle of the robot. From the CAD.
  private static final double INTAKE_NEAR = 0.40;
  private static final double INTAKE_FAR = 0.66;
  private static final double INTAKE_HALF_WIDTH = 0.30;

  // Where balls leave the shooter, from the CAD
  private static final double EXIT_X = -0.25;
  private static final double EXIT_Z = 0.50;
  private static final double[] LANES = {0.0, 0.075, -0.075};
  private static final double FLYWHEEL_RADIUS = 0.0508;

  // MEASURE: the ball leaves a bit slower than the flywheel's surface. 0.87 makes the 2026 shot
  // tables land in the hub.
  private static final double SHOT_EFFICIENCY = 0.87;

  // MEASURE: both are guesses. Count how many balls fit, and time how fast it empties.
  private static final int HOPPER_SIZE = 32;
  private static final double BALLS_PER_SECOND = 8.0;

  private static final class Flying {
    Translation3d position;
    Translation3d velocity;

    Flying(Translation3d position, Translation3d velocity) {
      this.position = position;
      this.velocity = velocity;
    }
  }

  private final List<Translation2d> onFloor = new ArrayList<>();
  private final List<Flying> flying = new ArrayList<>();
  private int hopper = 0;
  private int scored = 0;
  private int missed = 0;
  private int shots = 0;
  private double nextShot = 0.0; // Seconds until the next ball can leave

  public FuelSim() {
    reset(0);
  }

  /** Puts the balls back in the middle and preloads the robot. */
  public void reset(int preload) {
    onFloor.clear();
    flying.clear();
    hopper = preload;
    scored = 0;
    missed = 0;
    nextShot = 0.0;
    int rows = (int) (BOX_LENGTH / BALL_SPACING);
    int columns = (int) (BOX_WIDTH / BALL_SPACING);
    for (int row = 0; row < rows; row++) {
      for (int column = 0; column < columns; column++) {
        onFloor.add(
            new Translation2d(
                (row - (rows - 1) / 2.0) * BALL_SPACING,
                (column - (columns - 1) / 2.0) * BALL_SPACING));
      }
    }
  }

  /**
   * Moves everything forward by one loop.
   *
   * @param robotVelocity How fast the robot moves, relative to the robot.
   * @param intaking True if the intake is down and pulling in.
   * @param feeding True if the kicker is pushing balls into the flywheels.
   */
  public void update(
      Pose2d robot,
      ChassisVelocities robotVelocity,
      boolean intaking,
      boolean feeding,
      double flywheelRpm,
      double hoodDegrees,
      double seconds) {
    if (intaking) {
      pickUp(robot);
    }
    nextShot = Math.max(0.0, nextShot - seconds);
    if (feeding && hopper > 0 && nextShot <= 0.0) {
      shoot(robot, robotVelocity, flywheelRpm, hoodDegrees);
      nextShot = 1.0 / BALLS_PER_SECOND;
    }
    fly(seconds);
    log(robot);
  }

  private void pickUp(Pose2d robot) {
    Iterator<Translation2d> balls = onFloor.iterator();
    while (balls.hasNext() && hopper < HOPPER_SIZE) {
      // Turn the ball's field position into "how far in front of and beside the robot"
      Translation2d ball =
          balls.next().minus(robot.getTranslation()).rotateBy(robot.getRotation().unaryMinus());
      if (ball.getX() > INTAKE_NEAR
          && ball.getX() < INTAKE_FAR
          && Math.abs(ball.getY()) < INTAKE_HALF_WIDTH) {
        balls.remove();
        hopper++;
      }
    }
  }

  private void shoot(
      Pose2d robot, ChassisVelocities robotVelocity, double flywheelRpm, double hoodDegrees) {
    double speed = flywheelRpm * 2.0 * Math.PI / 60.0 * FLYWHEEL_RADIUS * SHOT_EFFICIENCY;
    // The hood angle is measured from straight up, so a bigger angle is a flatter shot
    double angle = Math.toRadians(hoodDegrees);
    Translation2d forward = new Translation2d(speed * Math.sin(angle), 0.0);

    // A moving robot throws the ball along with it
    Translation2d velocity =
        forward
            .plus(new Translation2d(robotVelocity.vx, robotVelocity.vy))
            .rotateBy(robot.getRotation());
    Translation2d exit =
        new Translation2d(EXIT_X, LANES[shots % LANES.length])
            .rotateBy(robot.getRotation())
            .plus(robot.getTranslation());
    flying.add(
        new Flying(
            new Translation3d(exit.getX(), exit.getY(), EXIT_Z),
            new Translation3d(velocity.getX(), velocity.getY(), speed * Math.cos(angle))));
    hopper--;
    shots++;
  }

  private void fly(double seconds) {
    Iterator<Flying> balls = flying.iterator();
    while (balls.hasNext()) {
      Flying ball = balls.next();
      Translation3d before = ball.position;
      ball.velocity = ball.velocity.minus(new Translation3d(0.0, 0.0, GRAVITY * seconds));
      ball.position = before.plus(ball.velocity.times(seconds));
      Translation2d spot = new Translation2d(ball.position.getX(), ball.position.getY());

      boolean fellPastHubTop = before.getZ() >= HUB_HEIGHT && ball.position.getZ() < HUB_HEIGHT;
      if (fellPastHubTop && spot.getDistance(FieldConstants.getHub()) < HUB_RADIUS) {
        balls.remove();
        scored++;
      } else if (ball.position.getZ() < BALL_RADIUS) {
        balls.remove();
        missed++;
        onFloor.add(
            new Translation2d(
                Math.clamp(spot.getX(), -FIELD_HALF_LENGTH, FIELD_HALF_LENGTH),
                Math.clamp(spot.getY(), -FIELD_HALF_WIDTH, FIELD_HALF_WIDTH)));
      }
    }
  }

  private void log(Pose2d robot) {
    List<Translation3d> balls = new ArrayList<>();
    for (Translation2d ball : onFloor) {
      balls.add(new Translation3d(ball.getX(), ball.getY(), BALL_RADIUS));
    }
    for (Flying ball : flying) {
      balls.add(ball.position);
    }
    for (int i = 0; i < hopper; i++) {
      // Stack them in the hopper: 4 across, 4 deep, 2 high
      Translation2d spot =
          new Translation2d(0.14 + 0.15 * (i / 4 % 4), -0.225 + 0.15 * (i % 4))
              .rotateBy(robot.getRotation())
              .plus(robot.getTranslation());
      balls.add(new Translation3d(spot.getX(), spot.getY(), 0.275 + 0.15 * (i / 16)));
    }
    Logger.recordOutput("FuelSim/Balls", balls.toArray(new Translation3d[0]));
    Logger.recordOutput("FuelSim/InHopper", hopper);
    Logger.recordOutput("FuelSim/Scored", scored);
    Logger.recordOutput("FuelSim/Missed", missed);
  }

  public int getInHopper() {
    return hopper;
  }

  public int getScored() {
    return scored;
  }

  public int getMissed() {
    return missed;
  }
}
