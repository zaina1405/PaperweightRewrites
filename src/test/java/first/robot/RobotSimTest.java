package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import first.robot.Superstructure.State;
import first.robot.commands.DriveCommands;
import first.robot.sim.FuelSim;
import first.robot.subsystems.drive.DriveConstants;
import java.util.concurrent.CountDownLatch;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.GamepadSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.system.Timer;

/**
 * Runs the whole robot program in simulation, pushes the joysticks like a driver would, and checks
 * that the robot goes the right way. Run it with "./gradlew test".
 */
class RobotSimTest {
  private static Robot robot;
  private static Thread robotThread;
  private static GamepadSim gamepad; // Driver
  private static GamepadSim operator;

  @BeforeAll
  static void startRobot() throws InterruptedException {
    assertTrue(HAL.initialize());
    SimHooks.pauseTiming();
    DriverStationSim.resetData();
    DriverStationSim.setDsAttached(true);
    gamepad = new GamepadSim(0); // Has to come after HAL.initialize()
    operator = new GamepadSim(1);
    DriverStationSim.notifyNewData();
    robot = new Robot();
    robotThread = new Thread(robot::startCompetition, "robot");
    robotThread.setDaemon(true);
    robotThread.start();
    SimHooks.waitForProgramStart();

    // The first loop is slow while Java loads everything, so wait until the loop is keeping up
    CountDownLatch warmedUp = new CountDownLatch(1);
    CommandScheduler.getInstance()
        .schedule(
            Commands.waitSeconds(0.5)
                .andThen(Commands.runOnce(warmedUp::countDown))
                .ignoringDisable(true));
    for (int i = 0; i < 500 && warmedUp.getCount() > 0; i++) {
      step(0.02);
      Thread.sleep(2);
    }
    assertEquals(0, warmedUp.getCount(), "Robot loop never started");
  }

  @AfterAll
  static void stopRobot() throws InterruptedException {
    robot.endCompetition();
    robotThread.join(2000);
    SimHooks.resumeTiming();
  }

  @BeforeEach
  void disable() {
    sticks(0.0, 0.0, 0.0);
    operator.setRightTriggerAxis(0.0);
    operator.setLeftTriggerAxis(0.0);
    DriverStationSim.setEnabled(false);
    step(1.0);
  }

  @Test
  void redForwardDrivesTowardBlueWall() {
    teleop(AllianceStationID.RED_1);
    sticks(1.0, 0.0, 0.0);
    step(2.0);
    assertTrue(pose().getX() > 3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getY(), 0.1);
  }

  @Test
  void blueForwardDrivesTowardRedWall() {
    teleop(AllianceStationID.BLUE_1);
    sticks(1.0, 0.0, 0.0);
    step(2.0);
    assertTrue(pose().getX() < -3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getY(), 0.1);
  }

  @Test
  void leftStickLeftDrivesLeft() {
    teleop(AllianceStationID.RED_1);
    sticks(0.0, 1.0, 0.0);
    step(2.0);
    assertTrue(pose().getY() > 3.0, "Pose was " + pose());
    assertEquals(0.0, pose().getX(), 0.3);
  }

  @Test
  void rightStickLeftTurnsCounterClockwise() {
    teleop(AllianceStationID.RED_1);
    sticks(0.0, 0.0, 0.5);
    step(0.5);
    double degrees = pose().getRotation().getDegrees();
    assertTrue(degrees > 5.0 && degrees < 170.0, "Angle was " + degrees);
    assertEquals(0.0, pose().getTranslation().getNorm(), 0.1);
  }

  @Test
  void holdingAFacesAwayFromDriver() {
    teleop(AllianceStationID.RED_1);
    robot
        .getRobotContainer()
        .getDrive()
        .setPose(new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(90.0)));
    gamepad.setFaceDownButton(true);
    DriverStationSim.notifyNewData();
    step(2.0);
    gamepad.setFaceDownButton(false);
    assertEquals(0.0, pose().getRotation().getDegrees(), 5.0);
  }

  @Test
  void topSpeedIsClose() {
    teleop(AllianceStationID.RED_1);
    sticks(1.0, 0.0, 0.0);
    step(1.5);
    double start = pose().getX();
    step(1.0);
    assertEquals(0.8 * DriveConstants.maxSpeedMetersPerSec, pose().getX() - start, 0.4);
  }

  @Test
  void doesNotMoveWhenDisabled() {
    teleop(AllianceStationID.RED_1);
    DriverStationSim.setEnabled(false);
    sticks(1.0, 0.0, 0.0);
    step(1.0);
    assertEquals(0.0, pose().getTranslation().getNorm(), 0.01);
  }

  // ---------- Shooting and intaking ----------

  @Test
  void shootUsesTheTableForTheDistance() {
    teleop(AllianceStationID.BLUE_1);
    setPose(new Pose2d(FieldConstants.BLUE_HUB.getX() + 3.0, 0.0, Rotation2d.PI));
    operator.setRightTriggerAxis(1.0);
    step(0.1);
    assertEquals(State.SPINNING_UP, superstructure().getState());
    step(2.0);
    assertEquals(State.FEEDING, superstructure().getState());
    assertEquals(1530.0, container().getShooter().getRpm(), 50.0);
    assertEquals(25.0, container().getShooter().getHoodDegrees(), 1.0);
    assertEquals(-75.0, container().getIntake().getPivotDegrees(), 1.0);

    // Let go: stop feeding and put the intake down
    operator.setRightTriggerAxis(0.0);
    step(1.0);
    assertEquals(State.IDLE, superstructure().getState());
    assertEquals(20.0, container().getShooter().getHoodDegrees(), 1.0);
    assertEquals(-130.0, container().getIntake().getPivotDegrees(), 1.0);
  }

  @Test
  void shootingWinsOverIntakingAndIntakingComesBack() {
    teleop(AllianceStationID.BLUE_1);
    operator.setLeftTriggerAxis(1.0);
    step(0.2);
    assertEquals(State.INTAKING, superstructure().getState());
    assertEquals(-6.0, container().getIntake().getRollerVolts());
    operator.setRightTriggerAxis(1.0);
    step(0.2);
    assertTrue(superstructure().getState() != State.INTAKING);
    operator.setRightTriggerAxis(0.0);
    step(0.2);
    assertEquals(State.INTAKING, superstructure().getState());
  }

  @Test
  void oneControllerCanDoEverythingInSimulation() {
    // With an operator, the driver's triggers do nothing
    teleop(AllianceStationID.BLUE_1);
    gamepad.setLeftTriggerAxis(1.0);
    step(0.2);
    assertEquals(State.IDLE, superstructure().getState());
    gamepad.setLeftTriggerAxis(0.0);

    // Unplug the operator
    DriverStationSim.setJoystickAxesAvailable(1, 0);
    DriverStationSim.setJoystickButtonsAvailable(1, 0);
    DriverStationSim.setJoystickPOVsAvailable(1, 0);
    try {
      step(0.1);
      fuel().reset(0);
      setPose(new Pose2d(2.0, 0.0, Rotation2d.PI));
      gamepad.setDpadDownButton(true);
      step(0.5);
      gamepad.setDpadDownButton(false);
      gamepad.setLeftTriggerAxis(1.0);
      sticks(0.7, 0.0, 0.0);
      step(1.5);
      sticks(0.0, 0.0, 0.0);
      gamepad.setLeftTriggerAxis(0.0);
      step(0.2);
      assertTrue(fuel().getInHopper() > 10, "Picked up " + fuel().getInHopper());

      setPose(new Pose2d(FieldConstants.BLUE_HUB.getX() + 2.5, 0.0, Rotation2d.PI));
      gamepad.setRightTriggerAxis(1.0);
      step(3.0);
      gamepad.setRightTriggerAxis(0.0);
      step(1.5);
      assertTrue(fuel().getScored() > 10, "Scored " + fuel().getScored());
      assertEquals(0, fuel().getMissed());
    } finally {
      operator = new GamepadSim(1); // Plug it back in for the other tests
      step(0.1);
    }
  }

  @Test
  void disablingStopsShooting() {
    teleop(AllianceStationID.BLUE_1);
    operator.setRightTriggerAxis(1.0);
    step(2.0);
    DriverStationSim.setEnabled(false);
    step(0.1);
    assertEquals(State.IDLE, superstructure().getState());
  }

  @Test
  void rightBumperFacesTheHubOnBothAlliances() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      teleop(station);
      setPose(
          FieldConstants.forAlliance(
              new Pose2d(FieldConstants.BLUE_HUB.getX() + 2.0, 2.0, Rotation2d.PI)));
      gamepad.setRightBumperButton(true);
      step(2.0);
      gamepad.setRightBumperButton(false);
      assertTrue(DriveCommands.isAimedAtHub(container().getDrive()), station + " " + pose());
      // Blue has to look toward the red side and toward -Y. Red is the same turned around.
      double expected = station == AllianceStationID.BLUE_1 ? -135.0 : 45.0;
      assertEquals(expected, pose().getRotation().getDegrees(), 4.0);
    }
  }

  @Test
  void homingResetsAndLetsGo() {
    teleop(AllianceStationID.BLUE_1);
    operator.setFaceLeftButton(true);
    step(2.0);
    operator.setFaceLeftButton(false);
    step(0.2);
    assertEquals(5.0, container().getIntake().getPivotDegrees(), 0.5);
    assertEquals(State.IDLE, superstructure().getState());
  }

  @Test
  void everyShootAutoAimsAndShoots() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      for (String name : new String[] {"Left", "Middle", "Right"}) {
        startAuto(station, "Shoot Preload (" + name + ")");
        step(5.0);
        String where = station + " " + name + " " + pose();
        assertEquals(State.FEEDING, superstructure().getState(), where);
        assertTrue(DriveCommands.isAimedAtHub(container().getDrive()), where);
        assertEquals(station == AllianceStationID.BLUE_1, pose().getX() > 0.0, where);
        step(4.0);
        assertEquals(State.IDLE, superstructure().getState(), where);
      }
    }
  }

  @Test
  void collectAutosGoThroughTheTrenchAndShootFromTheRightSpot() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      for (String name :
          new String[] {
            "Collect (Left)",
            "Collect (Right)",
            "Collect (Middle, Left Trench)",
            "Collect (Middle, Right Trench)"
          }) {
        boolean left = name.contains("Left");
        startAuto(station, name);
        double seconds = driveUntilShooting(name, left);
        System.out.printf("%s %s: shooting after %.1f s%n", station, name, seconds);
        assertEquals(5.84, bluePose().getX(), 0.15, name);
        assertEquals(left ? -2.235 : 2.235, bluePose().getY(), 0.15, name);
        assertTrue(DriveCommands.isAimedAtHub(container().getDrive()), name);
      }
    }
  }

  @Test
  void collectTwiceShootsTwice() {
    String name = "Collect Twice (Right)";
    startAuto(AllianceStationID.BLUE_1, name);
    double first = driveUntilShooting(name, false);
    step(6.5);
    double second = first + 6.5 + driveUntilShooting(name, false);
    System.out.printf("%s: shooting after %.1f s and %.1f s%n", name, first, second);
  }

  @Test
  void threeSwipesShootsOnTheMoveAndStaysInsideTheTrenchAndBump() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      for (String side : new String[] {"Left", "Right"}) {
        String name = "Three Swipes (" + side + ")";
        startAuto(station, name);
        int swipes = 0;
        State last = State.IDLE;
        double fastestShot = 0.0;
        for (int i = 0; i < 1000; i++) { // 20 s
          step(0.02);
          State now = superstructure().getState();
          if (now == State.INTAKING && last != State.INTAKING) {
            swipes++;
          }
          last = now;
          Pose2d blue = bluePose();
          double y = side.equals("Left") ? -blue.getY() : blue.getY();
          if (now == State.FEEDING) {
            var velocity = container().getDrive().getChassisVelocities();
            fastestShot = Math.max(fastestShot, Math.hypot(velocity.vx, velocity.vy));
            assertTrue(blue.getX() > 4.6, name + " shot from " + blue);
          }
          // Anywhere the robot overlaps the trench or the bump
          if (blue.getX() > 2.6 && blue.getX() < 4.7) {
            double angle = Math.abs(blue.getRotation().getDegrees());
            if (y > 2.5) {
              assertEquals(3.395, y, 0.15, name + " hit the trench at " + blue);
              assertEquals(180.0, angle, 10.0, name + " was crooked in the trench at " + blue);
            } else if (blue.getX() > 3.1 && blue.getX() < 4.2) {
              // The bump is 1.85 m wide. Turned 45 degrees, the robot needs 0.6 m on each side.
              assertEquals(1.525, y, 0.3, name + " missed the bump at " + blue);
              assertEquals(135.0, angle, 10.0, name + " was crooked on the bump at " + blue);
            }
          }
          assertTrue(blue.getX() > 0.0, name + " crossed the middle at " + blue);
        }
        System.out.printf(
            "%s %s: scored %d, missed %d, %d left after 20 s%n",
            station, name, fuel().getScored(), fuel().getMissed(), fuel().getInHopper());
        assertEquals(3, swipes, name);
        assertTrue(fastestShot > 0.4, name + " only shot at " + fastestShot + " m/s");
        assertEquals(0, fuel().getMissed(), name);
        assertTrue(fuel().getScored() >= 30, name + " scored " + fuel().getScored());
        assertTrue(fuel().getInHopper() >= 25, name + " has " + fuel().getInHopper());
      }
    }
  }

  @Test
  void driverCanShootWhileDriving() {
    for (double left : new double[] {0.5, -0.5}) {
      teleop(AllianceStationID.BLUE_1);
      setPose(new Pose2d(FieldConstants.BLUE_HUB.getX() + 2.5, left * 3.0, Rotation2d.PI));
      gamepad.setRightBumperButton(true);
      operator.setRightTriggerAxis(1.0);
      fuel().reset(0);
      step(1.5); // Aim and spin up first
      sticks(0.0, left, 0.0); // Blue's left is -Y, so this drives past the front of the hub
      step(0.5);
      fuel().reset(16);
      step(2.0);
      double speed = container().getDrive().getChassisVelocities().vy;
      sticks(0.0, 0.0, 0.0);
      operator.setRightTriggerAxis(0.0);
      gamepad.setRightBumperButton(false);
      step(1.5);
      System.out.printf(
          "Driving past at %.1f m/s: scored %d, missed %d%n",
          speed, fuel().getScored(), fuel().getMissed());
      assertEquals(0, fuel().getMissed());
      assertTrue(fuel().getScored() >= 12, "Only scored " + fuel().getScored());
    }
  }

  @Test
  void autoRecoversFromABump() {
    startAuto(AllianceStationID.BLUE_1, "Collect (Right)");
    step(2.5);
    Pose2d before = pose();
    setPose(new Pose2d(before.getX() - 0.6, before.getY() - 0.5, Rotation2d.fromDegrees(150.0)));
    driveUntilShooting("bumped", false);
    assertEquals(5.84, pose().getX(), 0.15);
    assertEquals(2.235, pose().getY(), 0.15);
  }

  @Test
  void autoFollowsACameraCorrection() {
    startAuto(AllianceStationID.BLUE_1, "Collect (Right)");
    step(2.5);
    Pose2d before = pose();
    container()
        .getDrive()
        .addVisionMeasurement(
            new Pose2d(before.getX() + 0.5, before.getY() - 0.5, before.getRotation()),
            Timer.getTimestamp(),
            VecBuilder.fill(0.001, 0.001, 0.001));
    double moved = pose().getTranslation().getDistance(before.getTranslation());
    assertTrue(moved > 0.3, "The camera only moved the robot by " + moved);
    driveUntilShooting("camera", false);
    assertEquals(5.84, pose().getX(), 0.15);
    assertEquals(2.235, pose().getY(), 0.15);
  }

  @Test
  void stuckRobotDoesNotShootFromTheWrongSide() {
    startAuto(AllianceStationID.BLUE_1, "Collect (Right)");
    for (int i = 0; i < 750; i++) {
      setPose(new Pose2d(0.5, 2.0, Rotation2d.PI)); // Pinned in the middle of the field
      step(0.02);
      assertTrue(superstructure().getState() != State.SPINNING_UP);
      assertTrue(superstructure().getState() != State.FEEDING);
    }
  }

  // ---------- Pretend balls ----------

  @Test
  void shotsScoreFromEveryDistanceInTheTable() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      for (double distance = 1.75; distance < 4.1; distance += 0.25) {
        teleop(station);
        fuel().reset(8);
        setPose(
            FieldConstants.forAlliance(
                new Pose2d(FieldConstants.BLUE_HUB.getX() + distance, 0.0, Rotation2d.PI)));
        operator.setRightTriggerAxis(1.0);
        step(4.5);
        operator.setRightTriggerAxis(0.0);
        step(1.5);
        assertEquals(8, fuel().getScored(), station + " at " + distance + " m");
      }
    }
  }

  @Test
  void everyAutoScores() {
    for (var station :
        new AllianceStationID[] {AllianceStationID.BLUE_1, AllianceStationID.RED_1}) {
      for (String name :
          new String[] {
            "Shoot Preload (Left)",
            "Shoot Preload (Middle)",
            "Shoot Preload (Right)",
            "Collect (Left)",
            "Collect (Right)",
            "Collect (Middle, Left Trench)",
            "Collect (Middle, Right Trench)",
            "Collect Twice (Right)"
          }) {
        startAuto(station, name);
        step(20.0); // A real auto is this long
        System.out.printf(
            "%s %s: scored %d, missed %d, %d left%n",
            station, name, fuel().getScored(), fuel().getMissed(), fuel().getInHopper());
        assertEquals(0, fuel().getMissed(), name);
        // The collect autos have to come back with a full hopper
        int expected = name.startsWith("Collect") ? 30 : 8;
        assertTrue(fuel().getScored() >= expected, name + " scored " + fuel().getScored());
      }
    }
  }

  // ---------- Helpers ----------

  private void startAuto(AllianceStationID station, String name) {
    disable();
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
    boolean found = false;
    for (var option : DriverStationSim.getOpModeOptions()) {
      if (option.name.equals(name)) {
        DriverStationSim.setOpMode(option.id);
        found = true;
      }
    }
    assertTrue(found, "No auto called " + name);
    DriverStationSim.setEnabled(true);
  }

  /** Runs until the robot feeds, and checks that it never touches the trench. Returns seconds. */
  private static double driveUntilShooting(String name, boolean left) {
    for (int i = 1; i < 750; i++) {
      step(0.02);
      Pose2d blue = bluePose();
      double sideways = left ? -blue.getY() : blue.getY();
      if (blue.getX() > 3.0 && blue.getX() < 4.3) {
        assertEquals(3.395, sideways, 0.12, name + " hit the trench at " + blue);
        double angle = Math.abs(blue.getRotation().minus(Rotation2d.PI).getDegrees());
        assertTrue(angle < 10.0, name + " was crooked in the trench at " + blue);
      }
      assertTrue(Math.abs(blue.getY()) < 3.6, name + " hit the wall at " + blue);
      assertTrue(blue.getX() > 0.0, name + " crossed the middle at " + blue);
      if (superstructure().getState() == State.FEEDING) {
        return i * 0.02;
      }
    }
    throw new AssertionError(name + " never shot. It stopped at " + pose());
  }

  /** The robot's pose as if we were blue. Turning the field around twice changes nothing. */
  private static Pose2d bluePose() {
    return FieldConstants.forAlliance(pose());
  }

  /** Enables teleop and puts the robot at the middle of the field, facing away from the driver. */
  private static void teleop(AllianceStationID station) {
    DriverStationSim.setAllianceStationId(station);
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    step(0.1);
    boolean blue = station == AllianceStationID.BLUE_1;
    robot
        .getRobotContainer()
        .getDrive()
        .setPose(new Pose2d(0.0, 0.0, blue ? Rotation2d.PI : Rotation2d.ZERO));
  }

  /** Pushes the sticks. Forward, left and counter-clockwise are positive here. */
  private static void sticks(double forward, double left, double turn) {
    gamepad.setLeftY(-forward);
    gamepad.setLeftX(-left);
    gamepad.setRightX(-turn);
    DriverStationSim.notifyNewData();
  }

  private static void step(double seconds) {
    for (int i = 0; i < Math.round(seconds / Constants.loopPeriodSecs); i++) {
      DriverStationSim.notifyNewData();
      SimHooks.stepTiming(Constants.loopPeriodSecs);
    }
  }

  private static Pose2d pose() {
    return robot.getRobotContainer().getDrive().getPose();
  }

  private static void setPose(Pose2d pose) {
    container().getDrive().setPose(pose);
  }

  private static RobotContainer container() {
    return robot.getRobotContainer();
  }

  private static FuelSim fuel() {
    return container().getFuelSim();
  }

  private static Superstructure superstructure() {
    return container().getSuperstructure();
  }
}
