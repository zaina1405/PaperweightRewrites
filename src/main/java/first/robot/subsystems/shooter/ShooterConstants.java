package first.robot.subsystems.shooter;

import org.wpilib.math.interpolation.InterpolatingDoubleTreeMap;

/**
 * Every number for the flywheels, kicker and hood. Values come from the 2026 robot unless they say
 * otherwise. Search for "MEASURE" to find the ones to check on the real robot.
 */
public final class ShooterConstants {
  // ---------- CAN IDs ----------

  public static final int kickerCanId = 41; // Falcon 500
  public static final int leftFlywheel1CanId = 42; // Kraken X60
  public static final int leftFlywheel2CanId = 43; // Kraken X60
  public static final int rightFlywheel1CanId = 44; // Kraken X60
  public static final int rightFlywheel2CanId = 45; // Kraken X60
  public static final int hoodCanId = 46; // NEO 550 on a Spark Max

  // ---------- Flywheels ----------

  // The left motors face the other way, so they spin backwards to push the ball the same way
  public static final boolean leftFlywheelInverted = true;
  public static final boolean rightFlywheelInverted = false;
  public static final double flywheelStatorLimitAmps = 80.0;
  public static final double flywheelSupplyLimitAmps = 40.0;
  public static final double flywheelRampSecs = 0.25; // Time to go from 0 to full power

  // MEASURE: check with SysId. Units are volts per rotation per second.
  public static final double flywheelKs = 0.11706;
  public static final double flywheelKv = 0.12336;
  public static final double flywheelKp = 0.17053;

  // Start feeding when the speed is at most this many rpm under or over the target. Going a bit
  // over is allowed, because a slightly long shot is better than a robot that refuses to shoot.
  //
  // MEASURE: in simulation, starting 50 rpm under made the first ball fall short from 3.25 m. If
  // the
  // robot refuses to shoot, tune flywheelKv before raising this.
  public static final double readyUnderRpm = 25.0;
  public static final double readyOverRpm = 150.0; // MEASURE: 2026 allowed any overspeed

  // MEASURE: each ball slows the wheels a little. Only stop feeding if they drop more than this.
  public static final double feedingToleranceRpm = 400.0;

  // ---------- Kicker ----------

  public static final double kickerVolts = 10.0;
  public static final double kickerStatorLimitAmps = 80.0; // New, 2026 had no limit set
  public static final double kickerSupplyLimitAmps = 40.0; // New, 2026 had no limit set

  // ---------- Hood ----------

  public static final boolean hoodInverted = true;
  public static final double hoodReduction = 900.0; // Motor turns per hood turn
  public static final double hoodDegreesPerMotorTurn = 360.0 / hoodReduction;
  public static final int hoodCurrentLimit = 20; // Amps, NEO 550s burn easily
  public static final double hoodMinDegrees = 20.0; // Resting on the hard stop
  public static final double hoodMaxDegrees = 35.0; // MEASURE: highest safe angle
  public static final double hoodKp = 0.01; // MEASURE: motor output per degree of error
  public static final double hoodToleranceDegrees = 1.0;

  // Homing: push gently down until the motor stalls, then call that spot 20 degrees
  public static final double hoodHomingVolts = -2.0; // MEASURE: 2026 used -3
  public static final double hoodHomingAmps = 10.0; // MEASURE: current when it hits the stop

  // ---------- Shot tables ----------

  // Meters to the hub -> flywheel rpm. Distances in between are blended, and distances past the
  // ends use the closest entry.
  public static final InterpolatingDoubleTreeMap rpmTable = new InterpolatingDoubleTreeMap();

  // Meters to the hub -> hood degrees
  public static final InterpolatingDoubleTreeMap hoodTable = new InterpolatingDoubleTreeMap();

  // Meters to the hub -> seconds the ball is in the air. Only matters for shooting while moving.
  //
  // MEASURE: these are calculated from the two tables above. Film a shot in slow motion and count
  // the time from leaving the robot to dropping into the hub.
  public static final InterpolatingDoubleTreeMap flightTimeTable = new InterpolatingDoubleTreeMap();

  static {
    rpmTable.put(1.45, 1415.0);
    rpmTable.put(1.76, 1435.0);
    rpmTable.put(2.07, 1445.0);
    rpmTable.put(2.38, 1490.0);
    rpmTable.put(2.45, 1500.0);
    rpmTable.put(2.69, 1510.0);
    rpmTable.put(3.0, 1530.0);
    rpmTable.put(3.31, 1550.0);
    rpmTable.put(3.6, 1590.0);
    rpmTable.put(4.0, 1660.0);

    hoodTable.put(1.45, 20.0);
    hoodTable.put(1.76, 21.0);
    hoodTable.put(2.07, 22.0);
    hoodTable.put(2.38, 23.0);
    hoodTable.put(2.69, 24.0);
    hoodTable.put(3.0, 25.0);
    hoodTable.put(3.31, 26.0);
    hoodTable.put(4.0, 30.0);

    flightTimeTable.put(1.45, 0.98);
    flightTimeTable.put(2.07, 0.99);
    flightTimeTable.put(2.69, 1.04);
    flightTimeTable.put(3.31, 1.06);
    flightTimeTable.put(4.0, 1.11);
  }

  // Manual shooting, for when the robot doesn't know where it is
  public static final double manualStartRpm = 1500.0;
  public static final double manualStepRpm = 50.0;
  public static final double manualMaxRpm = 3000.0;
  public static final double manualHoodDegrees = 20.0;

  private ShooterConstants() {}
}
