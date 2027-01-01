package first.robot.subsystems.intake;

import static first.robot.subsystems.intake.IntakeConstants.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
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
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/** The real intake: a Falcon for the rollers, a Falcon for the indexer, and a NEO pivot. */
public class IntakeIOReal implements IntakeIO {
  private final TalonFX roller;
  private final TalonFX indexer;
  private final SparkMax pivot;
  private final RelativeEncoder pivotEncoder;

  private final StatusSignal<Voltage> rollerVolts;
  private final StatusSignal<Current> rollerCurrent;
  private final StatusSignal<Voltage> indexerVoltage;
  private final StatusSignal<Current> indexerCurrent;

  private final VoltageOut voltageRequest = new VoltageOut(0.0);

  public IntakeIOReal() {
    CANBus bus = new CANBus(CanBuses.INTAKE);

    roller = new TalonFX(rollerCanId, bus);
    configure(roller, false);
    rollerVolts = roller.getMotorVoltage();
    rollerCurrent = roller.getStatorCurrent();

    indexer = new TalonFX(indexerCanId, bus);
    configure(indexer, indexerInverted);
    indexerVoltage = indexer.getMotorVoltage();
    indexerCurrent = indexer.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0, rollerVolts, rollerCurrent, indexerVoltage, indexerCurrent);
    roller.optimizeBusUtilization();
    indexer.optimizeBusUtilization();

    // REVLib 2027 only counts in motor turns, so every angle and gain is converted from degrees.
    // Speeds are in motor rpm: degrees per second / degrees per turn = turns per second, * 60 =
    // rpm.
    pivot = new SparkMax(CanBuses.INTAKE, pivotCanId, MotorType.kBrushless);
    pivotEncoder = pivot.getEncoder();
    var pivotConfig = new SparkMaxConfig();
    pivotConfig
        .inverted(pivotInverted)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(pivotCurrentLimit);
    pivotConfig
        .closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(pivotKp * pivotDegreesPerMotorTurn, 0.0, pivotKd * pivotDegreesPerMotorTurn)
        .maxMotion
        .cruiseVelocity(pivotMaxDegreesPerSec / pivotDegreesPerMotorTurn * 60.0)
        .maxAcceleration(pivotMaxDegreesPerSecSquared / pivotDegreesPerMotorTurn * 60.0);
    SparkUtil.tryUntilOk(
        5,
        () ->
            pivot.configure(
                pivotConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters));

    // The pivot has to be all the way up when the robot turns on
    resetPivotDegrees(PivotPosition.UP.degrees);
  }

  private static void configure(TalonFX motor, boolean inverted) {
    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted =
        inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive;
    config.CurrentLimits.StatorCurrentLimit = statorLimitAmps;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLimit = supplyLimitAmps;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    PhoenixUtil.tryUntilOk(5, () -> motor.getConfigurator().apply(config, 0.25));
  }

  @Override
  public void updateInputs(IntakeIOInputs inputs) {
    inputs.rollerConnected = BaseStatusSignal.refreshAll(rollerVolts, rollerCurrent).isOK();
    inputs.rollerVolts = rollerVolts.getValueAsDouble();
    inputs.rollerCurrentAmps = rollerCurrent.getValueAsDouble();

    inputs.indexerConnected = BaseStatusSignal.refreshAll(indexerVoltage, indexerCurrent).isOK();
    inputs.indexerVolts = indexerVoltage.getValueAsDouble();
    inputs.indexerCurrentAmps = indexerCurrent.getValueAsDouble();

    var pivotPosition = pivotEncoder.getPosition();
    var pivotCurrent = pivot.getOutputCurrent();
    inputs.pivotConnected = pivotPosition.isValid() && pivotCurrent.isValid();
    inputs.pivotDegrees = pivotPosition.get() * pivotDegreesPerMotorTurn;
    inputs.pivotVolts = pivot.getAppliedOutput().get() * pivot.getBusVoltage().get();
    inputs.pivotCurrentAmps = pivotCurrent.get();
  }

  @Override
  public void setRollerVolts(double volts) {
    roller.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setIndexerVolts(double volts) {
    indexer.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void setPivotDegrees(double degrees) {
    // MAXMotion speeds up and slows down smoothly instead of jumping to full power
    pivot
        .getClosedLoopController()
        .setSetpoint(degrees / pivotDegreesPerMotorTurn, ControlType.kMAXMotionPositionControl);
  }

  @Override
  public void setPivotVolts(double volts) {
    pivot.setVoltage(volts);
  }

  @Override
  public void resetPivotDegrees(double degrees) {
    SparkUtil.tryUntilOk(5, () -> pivotEncoder.setPosition(degrees / pivotDegreesPerMotorTurn));
  }
}
