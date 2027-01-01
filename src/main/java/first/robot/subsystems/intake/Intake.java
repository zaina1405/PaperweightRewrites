package first.robot.subsystems.intake;

import static first.robot.subsystems.intake.IntakeConstants.*;

import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.util.Alert;

/**
 * The intake rollers, the pivot they're mounted on, and the indexer that carries balls to the
 * shooter.
 *
 * <p>This class knows HOW to move the intake. {@link first.robot.Superstructure} decides WHEN.
 */
public class Intake extends SubsystemBase {
  private final IntakeIO io;
  private final IntakeIOInputsAutoLogged inputs = new IntakeIOInputsAutoLogged();

  private final Alert disconnectedAlert =
      new Alert("Disconnected intake motor. Check the log for which one.", Alert.Level.HIGH);
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.FALLING);

  public Intake(IntakeIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Intake", inputs);
    disconnectedAlert.set(
        !connectedDebounce.calculate(
            inputs.rollerConnected && inputs.indexerConnected && inputs.pivotConnected));

    // Commands are cancelled when the robot is disabled, so make sure nothing keeps its last order
    if (RobotState.isDisabled()) {
      io.setRollerVolts(0.0);
      io.setIndexerVolts(0.0);
      io.setPivotVolts(0.0);
    }
  }

  /** Runs the intake rollers. Negative pulls balls in. */
  public void setRollerVolts(double volts) {
    io.setRollerVolts(volts);
  }

  /** Turns the indexer on or off. */
  public void setIndexer(boolean on) {
    io.setIndexerVolts(on ? indexerVolts : 0.0);
  }

  /** Moves the pivot to a position and holds it there. */
  public void setPivot(PivotPosition position) {
    Logger.recordOutput("Intake/PivotTarget", position);
    io.setPivotDegrees(position.degrees);
  }

  /** Pushes the pivot up toward its stop. Used for homing. */
  public void pushPivotUp() {
    io.setPivotVolts(pivotHomingVolts);
  }

  /** Returns true if the pivot motor is pushing against something. */
  public boolean isPivotStalled() {
    return inputs.pivotCurrentAmps > pivotHomingAmps;
  }

  /** Stops the pivot without changing what angle it thinks it's at. */
  public void stopPivot() {
    io.setPivotVolts(0.0);
  }

  /** Stops the pivot and says "this is all the way up". */
  public void finishPivotHoming() {
    io.setPivotVolts(0.0);
    io.resetPivotDegrees(PivotPosition.UP.degrees);
  }

  public double getPivotDegrees() {
    return inputs.pivotDegrees;
  }

  public double getRollerVolts() {
    return inputs.rollerVolts;
  }
}
