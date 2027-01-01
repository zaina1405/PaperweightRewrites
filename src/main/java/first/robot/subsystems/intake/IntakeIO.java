package first.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

/** The list of things the intake hardware can do. See ShooterIO for why this exists. */
@GenerateBlank
public interface IntakeIO {
  @AutoLog
  public static class IntakeIOInputs {
    public boolean rollerConnected = false;
    public double rollerVolts = 0.0;
    public double rollerCurrentAmps = 0.0;

    public boolean indexerConnected = false;
    public double indexerVolts = 0.0;
    public double indexerCurrentAmps = 0.0;

    public boolean pivotConnected = false;
    public double pivotDegrees = 0.0;
    public double pivotVolts = 0.0;
    public double pivotCurrentAmps = 0.0;
  }

  /** Reads every sensor. */
  public void updateInputs(IntakeIOInputs inputs);

  /** Runs the intake rollers. Negative pulls balls in. */
  public void setRollerVolts(double volts);

  /** Runs the indexer, which carries balls to the kicker. */
  public void setIndexerVolts(double volts);

  /** Moves the pivot to an angle and holds it there. */
  public void setPivotDegrees(double degrees);

  /** Runs the pivot motor directly. Only used for homing. */
  public void setPivotVolts(double volts);

  /** Tells the pivot encoder what angle it is at right now. */
  public void resetPivotDegrees(double degrees);
}
