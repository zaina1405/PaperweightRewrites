// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot.util;

import com.ctre.phoenix6.StatusCode;
import java.util.function.Supplier;
import org.wpilib.driverstation.DriverStationErrors;

public class PhoenixUtil {
  /**
   * Attempts to run the command until no error is produced. If every attempt fails, the error is
   * sent to the Driver Station, so a motor that kept its old settings doesn't go unnoticed.
   */
  public static void tryUntilOk(int maxAttempts, Supplier<StatusCode> command) {
    StatusCode error = StatusCode.OK;
    for (int i = 0; i < maxAttempts; i++) {
      error = command.get();
      if (error.isOK()) return;
    }
    DriverStationErrors.reportError(
        "Phoenix setup failed after " + maxAttempts + " tries: " + error, true);
  }
}
