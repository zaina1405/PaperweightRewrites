package first.robot.subsystems.shooter;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import first.robot.Constants;
import java.util.Arrays;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;
import org.wpilib.math.util.MathUtil;
import org.wpilib.simulation.DCMotorSim;

/** A fake shooter for simulation. The flywheel spins up like a real one. The hood is simplified. */
public class ShooterIOSim implements ShooterIO {
  private static final DCMotor gearbox = DCMotor.getKrakenX60(4);
  private static final double hoodDegreesPerSec = 70.0;

  private final DCMotorSim flywheelSim =
      new DCMotorSim(Models.angularPositionFromPhysicalConstants(gearbox, 0.01, 1.0), gearbox);
  private double targetRpm = 0.0;
  private double kickerVolts = 0.0;
  private double hoodDegrees = hoodMinDegrees;
  private double hoodTarget = hoodMinDegrees;
  private double hoodVolts = 0.0;

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    // Same math as the real motor controller
    double rps = flywheelSim.getAngularVelocity() / (2.0 * Math.PI);
    double targetRps = targetRpm / 60.0;
    double volts =
        targetRpm == 0.0
            ? 0.0
            : flywheelKs + flywheelKv * targetRps + flywheelKp * (targetRps - rps);
    volts = Math.clamp(volts, -12.0, 12.0);
    double friction = rps > 0.1 ? flywheelKs : 0.0; // Bearings use up some of the voltage
    flywheelSim.setInputVoltage(volts - friction);
    flywheelSim.update(Constants.loopPeriodSecs);

    double step = hoodDegreesPerSec * Constants.loopPeriodSecs;
    if (hoodVolts != 0.0) {
      hoodDegrees = Math.max(hoodMinDegrees, hoodDegrees + Math.signum(hoodVolts) * step);
    } else {
      hoodDegrees += Math.clamp(hoodTarget - hoodDegrees, -step, step);
    }
    boolean onStop = hoodVolts < 0.0 && MathUtil.isNear(hoodMinDegrees, hoodDegrees, 0.01);

    Arrays.fill(inputs.flywheelConnected, true);
    Arrays.fill(inputs.flywheelRpm, flywheelSim.getAngularVelocity() / (2.0 * Math.PI) * 60.0);
    Arrays.fill(inputs.flywheelVolts, volts);
    Arrays.fill(inputs.flywheelCurrentAmps, Math.abs(flywheelSim.getMotorCurrent()) / 4.0);
    inputs.kickerConnected = true;
    inputs.kickerVolts = kickerVolts;
    inputs.hoodConnected = true;
    inputs.hoodDegrees = hoodDegrees;
    inputs.hoodVolts = hoodVolts;
    inputs.hoodCurrentAmps = onStop ? hoodCurrentLimit : 1.0;
  }

  @Override
  public void setFlywheelRpm(double rpm) {
    targetRpm = rpm;
  }

  @Override
  public void setKickerVolts(double volts) {
    kickerVolts = volts;
  }

  @Override
  public void setHoodDegrees(double degrees) {
    hoodVolts = 0.0;
    hoodTarget = degrees;
  }

  @Override
  public void setHoodVolts(double volts) {
    hoodVolts = volts;
    hoodTarget = hoodDegrees;
  }

  @Override
  public void resetHoodDegrees(double degrees) {
    hoodDegrees = degrees;
    hoodTarget = degrees;
  }
}
