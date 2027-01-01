package first.robot.subsystems.shooter;

import static first.robot.subsystems.shooter.ShooterConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import first.robot.CanBuses;
import first.robot.util.PhoenixUtil;
import first.robot.util.SparkUtil;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** The real shooter: four Krakens, a Falcon kicker, and a NEO 550 for the hood. */
public class ShooterIOReal implements ShooterIO {
  private final TalonFX[] flywheels = new TalonFX[4];
  private final TalonFX kicker;
  private final SparkMax hood;
  private final RelativeEncoder hoodEncoder;

  // Signals are values the motors send us over CAN
  private final BaseStatusSignal[][] flywheelSignals = new BaseStatusSignal[4][];
  private final StatusSignal<Voltage> kickerVolts;
  private final StatusSignal<Current> kickerCurrent;

  // Requests are orders we send to the motors
  private final VelocityVoltage velocityRequest = new VelocityVoltage(0.0);
  private final VoltageOut voltageRequest = new VoltageOut(0.0);
  private final NeutralOut coastRequest = new NeutralOut();

  public ShooterIOReal() {
    CANBus bus = new CANBus(CanBuses.SHOOTER);

    // Flywheels
    int[] ids = {leftFlywheel1CanId, leftFlywheel2CanId, rightFlywheel1CanId, rightFlywheel2CanId};
    for (int i = 0; i < 4; i++) {
      boolean inverted = i < 2 ? leftFlywheelInverted : rightFlywheelInverted;
      var config = new TalonFXConfiguration();
      config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
      config.MotorOutput.Inverted =
          inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
      config.CurrentLimits.StatorCurrentLimit = flywheelStatorLimitAmps;
      config.CurrentLimits.StatorCurrentLimitEnable = true;
      config.CurrentLimits.SupplyCurrentLimit = flywheelSupplyLimitAmps;
      config.CurrentLimits.SupplyCurrentLimitEnable = true;
      config.ClosedLoopRamps.VoltageClosedLoopRampPeriod = flywheelRampSecs;
      config.Slot0.kS = flywheelKs;
      config.Slot0.kV = flywheelKv;
      config.Slot0.kP = flywheelKp;

      TalonFX motor = new TalonFX(ids[i], bus);
      PhoenixUtil.tryUntilOk(5, () -> motor.getConfigurator().apply(config, 0.25));
      StatusSignal<AngularVelocity> velocity = motor.getVelocity();
      flywheelSignals[i] =
          new BaseStatusSignal[] {velocity, motor.getMotorVoltage(), motor.getStatorCurrent()};
      BaseStatusSignal.setUpdateFrequencyForAll(50.0, flywheelSignals[i]);
      motor.optimizeBusUtilization();
      flywheels[i] = motor;
    }

    // Kicker
    var kickerConfig = new TalonFXConfiguration();
    kickerConfig.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    kickerConfig.CurrentLimits.StatorCurrentLimit = kickerStatorLimitAmps;
    kickerConfig.CurrentLimits.StatorCurrentLimitEnable = true;
    kickerConfig.CurrentLimits.SupplyCurrentLimit = kickerSupplyLimitAmps;
    kickerConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
    kicker = new TalonFX(kickerCanId, bus);
    PhoenixUtil.tryUntilOk(5, () -> kicker.getConfigurator().apply(kickerConfig, 0.25));
    kickerVolts = kicker.getMotorVoltage();
    kickerCurrent = kicker.getStatorCurrent();
    BaseStatusSignal.setUpdateFrequencyForAll(50.0, kickerVolts, kickerCurrent);
    kicker.optimizeBusUtilization();

    // Hood
    hood = new SparkMax(CanBuses.SHOOTER, hoodCanId, MotorType.kBrushless);
    hoodEncoder = hood.getEncoder();
    var hoodConfig = new SparkMaxConfig();
    hoodConfig.inverted(hoodInverted).idleMode(IdleMode.kBrake).smartCurrentLimit(hoodCurrentLimit);
    // REVLib 2027 only counts in motor turns, so every angle and gain is converted from degrees
    hoodConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(hoodKp * hoodDegreesPerMotorTurn, 0.0, 0.0);
    SparkUtil.tryUntilOk(
        5,
        () ->
            hood.configure(
                hoodConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // The hood has to be resting on its bottom stop when the robot turns on
    resetHoodDegrees(hoodMinDegrees);
  }

  @Override
  public void updateInputs(ShooterIOInputs inputs) {
    for (int i = 0; i < 4; i++) {
      var signals = flywheelSignals[i];
      inputs.flywheelConnected[i] = BaseStatusSignal.refreshAll(signals).isOK();
      inputs.flywheelRpm[i] = signals[0].getValueAsDouble() * 60.0; // Rotations/sec to rpm
      inputs.flywheelVolts[i] = signals[1].getValueAsDouble();
      inputs.flywheelCurrentAmps[i] = signals[2].getValueAsDouble();
    }

    inputs.kickerConnected = BaseStatusSignal.refreshAll(kickerVolts, kickerCurrent).isOK();
    inputs.kickerVolts = kickerVolts.getValueAsDouble();
    inputs.kickerCurrentAmps = kickerCurrent.getValueAsDouble();

    var hoodPosition = hoodEncoder.getPosition();
    var hoodCurrent = hood.getOutputCurrent();
    inputs.hoodConnected = hoodPosition.isValid() && hoodCurrent.isValid();
    inputs.hoodDegrees = hoodPosition.get() * hoodDegreesPerMotorTurn;
    inputs.hoodVolts = hood.getAppliedOutput().get() * hood.getBusVoltage().get();
    inputs.hoodCurrentAmps = hoodCurrent.get();
  }

  @Override
  public void setFlywheelRpm(double rpm) {
    for (TalonFX motor : flywheels) {
      if (rpm == 0.0) {
        motor.setControl(coastRequest);
      } else {
        motor.setControl(velocityRequest.withVelocity(rpm / 60.0)); // Phoenix uses rotations/sec
      }
    }
  }

  @Override
  public void setKickerVolts(double volts) {
    kicker.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setHoodDegrees(double degrees) {
    hood.getClosedLoopController()
        .setSetpoint(degrees / hoodDegreesPerMotorTurn, ControlType.kPosition);
  }

  @Override
  public void setHoodVolts(double volts) {
    hood.setVoltage(volts);
  }

  @Override
  public void resetHoodDegrees(double degrees) {
    SparkUtil.tryUntilOk(5, () -> hoodEncoder.setPosition(degrees / hoodDegreesPerMotorTurn));
  }
}
