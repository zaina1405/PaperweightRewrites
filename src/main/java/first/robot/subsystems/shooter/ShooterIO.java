package first.robot.subsystems.shooter;

import org.littletonrobotics.junction.AutoLog;
import org.littletonrobotics.junction.GenerateBlank;

/**
 * The list of things the shooter hardware can do. {@link ShooterIOReal} does them with real motors
 * and {@link ShooterIOSim} fakes them, so the rest of the code doesn't care which one it has.
 */
@GenerateBlank
public interface ShooterIO {
  @AutoLog
  public static class ShooterIOInputs {
    // Order: left 1, left 2, right 1, right 2
    public boolean[] flywheelConnected = new boolean[4];
    public double[] flywheelRpm = new double[4];
    public double[] flywheelVolts = new double[4];
    public double[] flywheelCurrentAmps = new double[4];

    public boolean kickerConnected = false;
    public double kickerVolts = 0.0;
    public double kickerCurrentAmps = 0.0;

    public boolean hoodConnected = false;
    public double hoodDegrees = 0.0;
    public double hoodVolts = 0.0;
    public double hoodCurrentAmps = 0.0;
  }

  /** Reads every sensor. */
  public void updateInputs(ShooterIOInputs inputs);

  /** Spins all four flywheels at a speed. Zero lets them coast. */
  public void setFlywheelRpm(double rpm);

  /** Runs the kicker, which pushes balls into the flywheels. */
  public void setKickerVolts(double volts);

  /** Moves the hood to an angle and holds it there. */
  public void setHoodDegrees(double degrees);

  /** Runs the hood motor directly. Only used for homing. */
  public void setHoodVolts(double volts);

  /** Tells the hood encoder what angle it is at right now. */
  public void resetHoodDegrees(double degrees);
}
