package first.robot.subsystems.intake;

import static first.robot.subsystems.intake.IntakeConstants.*;

import first.robot.Constants;
import org.wpilib.math.util.MathUtil;

/** A fake intake for simulation. The pivot moves at a steady speed, which is close enough. */
public class IntakeIOSim implements IntakeIO {
  private double rollerVolts = 0.0;
  private double indexerVolts = 0.0;
  private double pivotDegrees = PivotPosition.UP.degrees;
  private double pivotTarget = PivotPosition.UP.degrees;
  private double pivotVolts = 0.0;

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    double step = pivotMaxDegreesPerSec * Constants.loopPeriodSecs;
    if (pivotVolts != 0.0) {
      pivotDegrees =
          Math.min(PivotPosition.UP.degrees, pivotDegrees + Math.signum(pivotVolts) * step);
    } else {
      pivotDegrees += Math.clamp(pivotTarget - pivotDegrees, -step, step);
    }
    boolean onStop =
        pivotVolts > 0.0 && MathUtil.isNear(PivotPosition.UP.degrees, pivotDegrees, 0.01);

    inputs.rollerConnected = true;
    inputs.rollerVolts = rollerVolts;
    inputs.indexerConnected = true;
    inputs.indexerVolts = indexerVolts;
    inputs.pivotConnected = true;
    inputs.pivotDegrees = pivotDegrees;
    inputs.pivotVolts = pivotVolts;
    inputs.pivotCurrentAmps = onStop ? pivotCurrentLimit : 5.0;
  }

  @Override
  public void setRollerVolts(double volts) {
    rollerVolts = volts;
  }

  @Override
  public void setIndexerVolts(double volts) {
    indexerVolts = volts;
  }

  @Override
  public void setPivotDegrees(double degrees) {
    pivotVolts = 0.0;
    pivotTarget = degrees;
  }

  @Override
  public void setPivotVolts(double volts) {
    pivotVolts = volts;
    pivotTarget = pivotDegrees;
  }

  @Override
  public void resetPivotDegrees(double degrees) {
    pivotDegrees = degrees;
    pivotTarget = degrees;
  }
}
