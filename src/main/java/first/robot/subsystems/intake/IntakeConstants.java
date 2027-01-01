package first.robot.subsystems.intake;

/**
 * Every number for the intake rollers, pivot and indexer. Values come from the 2026 robot unless
 * they say otherwise. Search for "MEASURE" to find the ones to check on the real robot.
 */
public final class IntakeConstants {
  // ---------- CAN IDs ----------

  public static final int rollerCanId = 51; // Falcon 500
  public static final int indexerCanId = 52; // Falcon 500
  public static final int pivotCanId = 53; // NEO on a Spark Max

  // ---------- Rollers and indexer ----------

  public static final double intakeVolts = -6.0; // Negative pulls balls in
  public static final double outtakeVolts = 6.0;
  public static final double feedRollerVolts = -3.0; // Slowly pushes balls along while shooting
  public static final double indexerVolts = 10.0;
  public static final boolean indexerInverted = true;
  public static final double statorLimitAmps = 120.0;
  public static final double supplyLimitAmps = 60.0;

  // ---------- Pivot ----------

  public static final boolean pivotInverted = true;
  public static final double pivotReduction = 47.53; // Motor turns per pivot turn
  public static final double pivotDegreesPerMotorTurn = 360.0 / pivotReduction;
  public static final int pivotCurrentLimit = 50; // Amps
  public static final double pivotKp = 0.08; // MEASURE: motor output per degree of error
  public static final double pivotKd = 0.02;

  // MEASURE: how fast the pivot may swing. 2026 had no real limit (it was set to 45000 degrees per
  // second), so it always slammed at full power. Raise these if it's too slow.
  public static final double pivotMaxDegreesPerSec = 360.0;
  public static final double pivotMaxDegreesPerSecSquared = 1080.0;

  // Homing: push up until the motor stalls, then call that spot "up"
  public static final double pivotHomingVolts = 6.0;
  public static final double pivotHomingAmps = 35.0;

  /** The places the pivot can go. */
  public enum PivotPosition {
    UP(5.0),
    MIDDLE(-75.0), // Out of the way while shooting
    DOWN(-130.0);

    public final double degrees;

    PivotPosition(double degrees) {
      this.degrees = degrees;
    }
  }

  private IntakeConstants() {}
}
