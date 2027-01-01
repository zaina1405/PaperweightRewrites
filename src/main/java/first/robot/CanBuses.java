package first.robot;

import org.wpilib.hardware.bus.CANPort;

/**
 * Which Systemcore CAN port each part of the robot is plugged into.
 *
 * <p>This is the only place to change when the wiring changes. Every motor and the gyro read their
 * port from here.
 */
public final class CanBuses {
  /**
   * false: every device is on one CAN line, plugged into CAN_S0.
   *
   * <p>true: the drive, shooter and intake each have their own line.
   */
  public static final boolean SEPARATE_BUSES = false;

  // MEASURE: check these against the ports you really plug into
  public static final CANPort DRIVE = CANPort.CAN_S0; // Swerve motors and the Pigeon 2
  public static final CANPort SHOOTER = SEPARATE_BUSES ? CANPort.CAN_S1 : CANPort.CAN_S0;
  public static final CANPort INTAKE = SEPARATE_BUSES ? CANPort.CAN_S2 : CANPort.CAN_S0;

  private CanBuses() {}
}
