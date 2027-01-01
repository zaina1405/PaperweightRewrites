package first.robot;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Places on the 2026 field, in meters.
 *
 * <p>In WPILib 2027, (0, 0) is the middle of the field and +X points at the blue wall. In 2026 it
 * was the corner next to the blue wall, so these numbers look different from the old code.
 *
 * <p>Only blue positions are written down. The red side is the same field turned around 180°, so
 * red positions are calculated. That way the two sides can't disagree.
 */
public final class FieldConstants {
  /** Center of the blue hub, from the middle of the AprilTags around it. */
  public static final Translation2d BLUE_HUB = new Translation2d(3.645, 0.0);

  // 2026 starting spots, converted to the new coordinates. Left and right are as the driver sees
  // them. The robot faces away from the driver.
  public static final Pose2d BLUE_START_LEFT = new Pose2d(4.27, -3.40, Rotation2d.PI);
  public static final Pose2d BLUE_START_MIDDLE = new Pose2d(4.84, -0.06, Rotation2d.PI);
  public static final Pose2d BLUE_START_RIGHT = new Pose2d(4.27, 3.39, Rotation2d.PI);

  private FieldConstants() {}

  /** Returns true if we're on the blue alliance. Red is assumed until the alliance is known. */
  public static boolean isBlue() {
    return MatchState.getAlliance().equals(Optional.of(Alliance.BLUE));
  }

  /** Returns the center of our own hub. */
  public static Translation2d getHub() {
    return isBlue() ? BLUE_HUB : BLUE_HUB.unaryMinus();
  }

  /** Turns a blue pose into the matching pose for our alliance. */
  public static Pose2d forAlliance(Pose2d bluePose) {
    return isBlue()
        ? bluePose
        : new Pose2d(
            bluePose.getTranslation().unaryMinus(), bluePose.getRotation().plus(Rotation2d.PI));
  }

  /** Returns how far the robot is from our hub, in meters. */
  public static double getHubDistance(Pose2d robot) {
    return robot.getTranslation().getDistance(getHub());
  }

  /** Returns the direction the robot has to face to point at our hub. */
  public static Rotation2d getHubHeading(Pose2d robot) {
    Translation2d toHub = getHub().minus(robot.getTranslation());
    return new Rotation2d(Math.atan2(toHub.getY(), toHub.getX()));
  }
}
