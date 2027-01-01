package first.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.subsystems.intake.IntakeIO;
import first.robot.subsystems.intake.IntakeIOReal;
import first.robot.subsystems.shooter.ShooterIO;
import first.robot.subsystems.shooter.ShooterIOReal;
import first.robot.subsystems.vision.VisionConstants;
import first.robot.subsystems.vision.VisionIO;
import first.robot.subsystems.vision.VisionIOLimelight;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Creates the real hardware code with no motors connected. This catches missing libraries and
 * crashes at startup. It can't tell if the motors would move the right way.
 */
class HardwareLoadTest {
  @Test
  void realHardwareCodeStarts() {
    assertTrue(HAL.initialize());
    var intake = new IntakeIOReal();
    intake.updateInputs(new IntakeIO.IntakeIOInputs());
    intake.setPivotDegrees(-75.0);
    var shooter = new ShooterIOReal();
    shooter.updateInputs(new ShooterIO.ShooterIOInputs());
    shooter.setFlywheelRpm(1500.0);
    shooter.setHoodDegrees(25.0);
    new VisionIOLimelight(
            VisionConstants.camera0Name, VisionConstants.robotToCamera0, () -> Rotation2d.ZERO)
        .updateInputs(new VisionIO.VisionIOInputs());
  }
}
