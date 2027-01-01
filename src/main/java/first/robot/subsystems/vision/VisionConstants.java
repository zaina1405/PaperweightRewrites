// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.subsystems.vision;

import org.wpilib.drivers.vision.limelight.Limelight;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.util.UnitConversions;

/** Camera names and positions, and how much to trust what they see. */
public class VisionConstants {
  // Where every AprilTag is. MEASURE: use FRC_2026_REBUILT_ANDY_MARK if you play on that field.
  public static Field field = Field.loadField(Fields.FRC_2026_REBUILT_WELDED);

  // MEASURE: cameras plugged into the Systemcore's USB ports are named limelightsc0 to
  // limelightsc3. A separate Limelight uses the name you gave it, such as "limelight-front".
  public static String camera0Name = Limelight.SYSTEMCORE_USB0;
  public static String camera1Name = Limelight.SYSTEMCORE_USB1;

  // MEASURE: where each camera is, from the center of the robot on the floor. Forward, left and up
  // are positive, in meters. A negative pitch tilts the camera up. These are the 2026 values.
  public static Transform3d robotToCamera0 = // "cam1" in 2026, faces forward
      new Transform3d(
          -0.213, 0.027, 0.509, new Rotation3d(0.0, UnitConversions.degreesToRadians(-15.0), 0.0));
  public static Transform3d robotToCamera1 = // "rearCam" in 2026, faces backward
      new Transform3d(
          0.213,
          0.110,
          0.508,
          new Rotation3d(0.0, UnitConversions.degreesToRadians(-15.0), Math.PI));
  public static Transform3d[] robotToCameras = new Transform3d[] {robotToCamera0, robotToCamera1};

  // Ignore a position if the camera is this unsure, or if it says we're this far off the floor
  public static double maxAmbiguity = 0.3;
  public static double maxZError = 0.75; // Meters

  // How much error to expect from 1 tag at 1 meter. Bigger means trust it less. Distance and the
  // number of tags are taken into account automatically.
  public static double linearStdDevBaseline = 0.02; // Meters
  public static double angularStdDevBaseline = 0.06; // Radians

  // Raise one of these to trust that camera less
  public static double[] cameraStdDevFactors = new double[] {1.0, 1.0};

  // MegaTag 2 uses the gyro's angle, so its position is steadier but it can't correct the angle
  public static double linearStdDevMegatag2Factor = 0.5;
  public static double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY;
}
