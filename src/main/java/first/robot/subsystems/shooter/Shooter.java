package first.robot.subsystems.shooter;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.util.Alert;

/**
 * The flywheels, kicker and hood.
 *
 * <p>This class knows HOW to move the shooter. {@link first.robot.Superstructure} decides WHEN.
 */
public class Shooter extends SubsystemBase {
  private final ShooterIO io;
  private final ShooterIOInputsAutoLogged inputs = new ShooterIOInputsAutoLogged();

  private final Alert disconnectedAlert =
      new Alert("Disconnected shooter motor. Check the log for which one.", Alert.Level.HIGH);
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.FALLING);

  @AutoLogOutput private double targetRpm = 0.0;
  @AutoLogOutput private double targetHoodDegrees = hoodMinDegrees;

  public Shooter(ShooterIO io) {
    this.io = io;
  }

  @Override
  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Shooter", inputs);

    boolean connected = inputs.kickerConnected && inputs.hoodConnected;
    for (boolean flywheel : inputs.flywheelConnected) {
      connected &= flywheel;
    }
    disconnectedAlert.set(!connectedDebounce.calculate(connected));

    // Commands are cancelled when the robot is disabled, so make sure nothing keeps its last order
    if (RobotState.isDisabled()) {
      stop();
    }
  }

  /** Spins up the flywheels and moves the hood. */
  public void aim(double rpm, double hoodDegrees) {
    targetRpm = rpm;
    targetHoodDegrees = Math.clamp(hoodDegrees, hoodMinDegrees, hoodMaxDegrees);
    io.setFlywheelRpm(targetRpm);
    io.setHoodDegrees(targetHoodDegrees);
  }

  /** Lets the flywheels coast and puts the hood back down. */
  public void rest() {
    aim(0.0, hoodMinDegrees);
  }

  /** Turns the kicker on or off. */
  public void setKicker(boolean on) {
    io.setKickerVolts(on ? kickerVolts : 0.0);
  }

  /** Cuts power to everything. */
  public void stop() {
    targetRpm = 0.0;
    io.setFlywheelRpm(0.0);
    io.setKickerVolts(0.0);
    io.setHoodVolts(0.0);
  }

  /** Returns true if the flywheels and hood are both where they should be. */
  @AutoLogOutput
  public boolean isReady() {
    return targetRpm > 0.0
        && getRpm() > targetRpm - readyUnderRpm
        && getRpm() < targetRpm + readyOverRpm
        && Math.abs(inputs.hoodDegrees - targetHoodDegrees) < hoodToleranceDegrees;
  }

  /** Returns true if the flywheels are still fast enough to keep feeding balls. */
  public boolean canKeepFeeding() {
    return targetRpm > 0.0 && Math.abs(getRpm() - targetRpm) < feedingToleranceRpm;
  }

  /** Returns the average speed of the flywheel motors that are connected. */
  @AutoLogOutput
  public double getRpm() {
    double sum = 0.0;
    int count = 0;
    for (int i = 0; i < inputs.flywheelRpm.length; i++) {
      if (inputs.flywheelConnected[i]) {
        sum += inputs.flywheelRpm[i];
        count++;
      }
    }
    return count == 0 ? 0.0 : sum / count;
  }

  /** Pushes the hood down toward its stop. Used for homing. */
  public void pushHoodDown() {
    io.setHoodVolts(hoodHomingVolts);
  }

  /** Returns true if the hood motor is pushing against something. */
  public boolean isHoodStalled() {
    return inputs.hoodCurrentAmps > hoodHomingAmps;
  }

  /** Stops the hood without changing what angle it thinks it's at. */
  public void stopHood() {
    io.setHoodVolts(0.0);
  }

  /** Stops the hood and says "this is the bottom". */
  public void finishHoodHoming() {
    io.setHoodVolts(0.0);
    io.resetHoodDegrees(hoodMinDegrees);
  }

  public double getHoodDegrees() {
    return inputs.hoodDegrees;
  }
}
