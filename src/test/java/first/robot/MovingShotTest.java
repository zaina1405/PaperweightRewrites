package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.subsystems.shooter.ShooterConstants;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Translation2d;

/** Checks the math for shooting while moving. */
class MovingShotTest {
  private static final Translation2d HUB = new Translation2d(3.645, 0.0);
  private static final Translation2d ROBOT = new Translation2d(6.0, 1.0);

  @Test
  void standingStillAimsAtTheHub() {
    Translation2d aim = MovingShot.getAimPoint(HUB, ROBOT, Translation2d.ZERO);
    assertEquals(0.0, aim.getDistance(HUB), 1e-9);
  }

  @Test
  void theRobotsSpeedCarriesTheBallIntoTheHub() {
    Translation2d velocity = new Translation2d(0.5, 1.5);
    Translation2d aim = MovingShot.getAimPoint(HUB, ROBOT, velocity);
    double flightTime = ShooterConstants.flightTimeTable.get(aim.getDistance(ROBOT));
    Translation2d landing = aim.plus(velocity.times(flightTime));
    assertEquals(0.0, landing.getDistance(HUB), 0.01);
  }
}
