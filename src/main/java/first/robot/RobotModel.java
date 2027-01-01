package first.robot;

import static first.robot.subsystems.shooter.ShooterConstants.hoodMinDegrees;

import first.robot.subsystems.intake.IntakeConstants.PivotPosition;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

/**
 * Where the moving parts are on the 3D model in AdvantageScope. This is only for looking at, the
 * robot doesn't use it.
 *
 * <p>The model is in the advantagescope folder. Its parts are in this order: 0 is the intake, 1 is
 * the hopper, 2 is the hood. The joints and how far they move come from the mates in the CAD. If a
 * joint moves here, change its zeroedPosition in config.json too.
 */
public final class RobotModel {
  // Joints in meters from the middle of the robot on the floor. +X is forward, +Z is up.
  private static final double INTAKE_JOINT_X = 0.292;
  private static final double INTAKE_JOINT_Z = 0.224;
  private static final double HOOD_JOINT_X = -0.1015;
  private static final double HOOD_JOINT_Z = 0.4125;

  private static final double HOPPER_TRAVEL = 0.3048; // Meters

  private RobotModel() {}

  /** Returns the pose of each moving part, in the order the model has them. */
  public static Pose3d[] getComponentPoses(double pivotDegrees, double hoodDegrees) {
    // The CAD is drawn with the intake down and the hood resting, so angles are measured from
    // there.
    // Turning around +Y tips the front down, so lifting the intake is negative.
    double down = PivotPosition.DOWN.degrees;
    double intakeLift = pivotDegrees - down;
    double hoodLift = hoodDegrees - hoodMinDegrees;

    // The intake pushes the hopper out. The real linkage isn't this even, but it's close.
    double folded = Math.clamp(intakeLift / (PivotPosition.UP.degrees - down), 0.0, 1.0);

    return new Pose3d[] {
      new Pose3d(INTAKE_JOINT_X, 0.0, INTAKE_JOINT_Z, pitch(-intakeLift)),
      new Pose3d(-HOPPER_TRAVEL * folded, 0.0, 0.0, Rotation3d.ZERO),
      new Pose3d(HOOD_JOINT_X, 0.0, HOOD_JOINT_Z, pitch(hoodLift))
    };
  }

  private static Rotation3d pitch(double degrees) {
    return new Rotation3d(0.0, Math.toRadians(degrees), 0.0);
  }
}
