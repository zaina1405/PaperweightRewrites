package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;

class RobotModelTest {
  @Test
  void partsMatchTheCadWhenTheIntakeIsDownAndTheHoodIsResting() {
    for (Pose3d pose : RobotModel.getComponentPoses(-130.0, 20.0)) {
      assertEquals(0.0, pose.getRotation().getY(), 1e-9);
    }
    assertEquals(0.0, RobotModel.getComponentPoses(-130.0, 20.0)[1].getX(), 1e-9);
  }

  @Test
  void raisingTheIntakeLiftsItAndPullsTheHopperIn() {
    Pose3d[] poses = RobotModel.getComponentPoses(-75.0, 20.0);
    // A spot 30 cm in front of the joint should go up
    Pose3d tip = poses[0].transformBy(new Transform3d(0.3, 0.0, 0.0, Rotation3d.ZERO));
    assertTrue(tip.getZ() > poses[0].getZ() + 0.2, "Tip was at " + tip);
    assertTrue(poses[1].getX() < -0.1);
  }
}
