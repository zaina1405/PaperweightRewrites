// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD license
// that can be found in the AdvantageKit-License.md file
// at the root directory of this project.

package first.robot;

import static first.robot.subsystems.shooter.ShooterConstants.manualStepRpm;
import static first.robot.subsystems.vision.VisionConstants.*;

import first.robot.Superstructure.Goal;
import first.robot.commands.DriveCommands;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.GyroIOBlank;
import first.robot.subsystems.drive.GyroIOPigeon2;
import first.robot.subsystems.drive.ModuleIOBlank;
import first.robot.subsystems.drive.ModuleIOSim;
import first.robot.subsystems.drive.ModuleIOSpark;
import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.intake.IntakeConstants.PivotPosition;
import first.robot.subsystems.intake.IntakeIOBlank;
import first.robot.subsystems.intake.IntakeIOReal;
import first.robot.subsystems.intake.IntakeIOSim;
import first.robot.subsystems.shooter.Shooter;
import first.robot.subsystems.shooter.ShooterIOBlank;
import first.robot.subsystems.shooter.ShooterIOReal;
import first.robot.subsystems.shooter.ShooterIOSim;
import first.robot.subsystems.vision.Vision;
import first.robot.subsystems.vision.VisionIOBlank;
import first.robot.subsystems.vision.VisionIOLimelight;
import first.robot.util.OpModeChooser;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.RobotModeTriggers;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Gamepad;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;

/**
 * Builds the robot and connects buttons to commands. Start here to see what each button does.
 *
 * <p>There is no loop in this file. Each line in {@link #configureButtonBindings} says "when this
 * happens, run that", and the command scheduler does the rest.
 */
public class RobotContainer {
  private final Drive drive;
  private final Intake intake;
  private final Shooter shooter;
  private final Vision vision;
  private final Superstructure superstructure;

  private final CommandGamepad driver = new CommandGamepad(0);
  private final CommandGamepad operator = new CommandGamepad(1);

  private final OpModeChooser<Command> autoChooser = new OpModeChooser<>(RobotMode.AUTONOMOUS);

  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, use the real motors and sensors
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOSpark(0),
                new ModuleIOSpark(1),
                new ModuleIOSpark(2),
                new ModuleIOSpark(3));
        intake = new Intake(new IntakeIOReal());
        shooter = new Shooter(new ShooterIOReal());
        vision =
            new Vision(
                drive::addVisionMeasurement,
                drive::getPose,
                new VisionIOLimelight(camera0Name, robotToCamera0, drive::getRotation),
                new VisionIOLimelight(camera1Name, robotToCamera1, drive::getRotation));
        break;

      case SIM:
        // Simulation, use fake motors. There are no fake cameras.
        drive =
            new Drive(
                new GyroIOBlank(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim(),
                new ModuleIOSim());
        intake = new Intake(new IntakeIOSim());
        shooter = new Shooter(new ShooterIOSim());
        vision = new Vision(drive::addVisionMeasurement, drive::getPose);
        break;

      default:
        // Replaying a log, so the values come from the log instead of any motors
        drive =
            new Drive(
                new GyroIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank(),
                new ModuleIOBlank());
        intake = new Intake(new IntakeIOBlank());
        shooter = new Shooter(new ShooterIOBlank());
        vision =
            new Vision(
                drive::addVisionMeasurement,
                drive::getPose,
                new VisionIOBlank(),
                new VisionIOBlank());
        break;
    }

    superstructure =
        new Superstructure(intake, shooter, () -> FieldConstants.getHubDistance(drive.getPose()));

    configureAutos();
    configureButtonBindings();
  }

  private void configureAutos() {
    // TODO: Add the 2026 paths once PathPlannerLib supports the 2027 beta
    autoChooser.addDefault("Do Nothing", Commands.none().withName("DoNothing"));
    autoChooser.add("Shoot Preload (Left)", shootPreload(FieldConstants.BLUE_START_LEFT));
    autoChooser.add("Shoot Preload (Middle)", shootPreload(FieldConstants.BLUE_START_MIDDLE));
    autoChooser.add("Shoot Preload (Right)", shootPreload(FieldConstants.BLUE_START_RIGHT));

    // Tests for measuring the robot. See the README.
    autoChooser.add(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.add(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.add(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
    autoChooser.add(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
    autoChooser.add(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
  }

  /** Turns in place to face the hub, then shoots for 5 seconds. */
  private Command shootPreload(Pose2d blueStart) {
    return Commands.sequence(
            // The alliance is looked up when auto starts, not when the robot turns on
            Commands.runOnce(() -> drive.setPose(FieldConstants.forAlliance(blueStart)), drive),
            aimAtHubStandingStill().until(() -> DriveCommands.isAimedAtHub(drive)).withTimeout(2.0),
            superstructure.follow(Goal.SHOOT).withTimeout(5.0).deadlineFor(aimAtHubStandingStill()),
            Commands.runOnce(drive::stop, drive))
        .withName("ShootPreload");
  }

  private Command aimAtHubStandingStill() {
    return DriveCommands.aimAtHub(drive, () -> 0.0, () -> 0.0);
  }

  private void configureButtonBindings() {
    // DriveCommands has its own deadband, which works better for a round joystick
    Gamepad sticks = driver.getGamepad();
    sticks.setLeftXDeadband(0.0);
    sticks.setLeftYDeadband(0.0);
    sticks.setRightXDeadband(0.0);
    sticks.setRightYDeadband(0.0);

    // ---------- Driver (port 0) ----------

    // Sticks drive whenever nothing else is using the drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive, () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX()));

    // Hold right bumper: keep facing the hub, left stick still drives
    Trigger aim = driver.rightBumper();
    aim.whileTrue(
        DriveCommands.aimAtHub(drive, () -> -driver.getLeftY(), () -> -driver.getLeftX()));

    // Hold A: face straight away from our driver station
    driver
        .faceDown()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -driver.getLeftY(),
                () -> -driver.getLeftX(),
                DriveCommands::getDriverForward));

    // X: lock the wheels in an X until the driver moves, so the robot is hard to push
    driver.faceLeft().onTrue(Commands.runOnce(drive::stopWithX, drive).withName("StopWithX"));

    // B: press when the robot faces straight away from us to fix "forward"
    driver.faceRight().onTrue(DriveCommands.resetHeading(drive));

    // Lock the wheels by themselves while shooting, unless the driver is moving or aiming
    Trigger sticksMoving =
        new Trigger(() ->
            Math.hypot(driver.getLeftX(), driver.getLeftY()) > DriveCommands.DEADBAND
                || Math.abs(driver.getRightX()) > DriveCommands.DEADBAND);
    RobotModeTriggers.teleop()
        .and(superstructure::isFeeding)
        .and(sticksMoving.negate())
        .and(aim.negate())
        .and(driver.faceDown().negate())
        .whileTrue(Commands.run(drive::stopWithX, drive).withName("LockWhileShooting"));

    // ---------- Operator (port 1) ----------

    // Hold right trigger: shoot. Hold B too for manual speed, when the robot is lost.
    Trigger shoot = operator.rightTrigger(0.1);
    shoot.whileTrue(
        superstructure
            .follow(() -> operator.faceRight().getAsBoolean() ? Goal.SHOOT_MANUAL : Goal.SHOOT)
            .withName("Shoot"));

    // Y and A: manual speed up and down
    operator.faceUp().onTrue(superstructure.changeManualRpm(manualStepRpm));
    operator.faceDown().onTrue(superstructure.changeManualRpm(-manualStepRpm));

    // Hold left trigger: intake. Hold left bumper: spit out. Shooting wins if both are held.
    Trigger intakeTrigger = operator.leftTrigger(0.1).and(shoot.negate());
    intakeTrigger.whileTrue(superstructure.follow(Goal.INTAKE));
    operator
        .leftBumper()
        .and(shoot.negate())
        .and(intakeTrigger.negate())
        .whileTrue(superstructure.follow(Goal.OUTTAKE));

    // D-pad: intake pivot
    operator.dpadUp().onTrue(superstructure.setPivot(PivotPosition.UP));
    operator.dpadLeft().onTrue(superstructure.setPivot(PivotPosition.MIDDLE));
    operator.dpadDown().onTrue(superstructure.setPivot(PivotPosition.DOWN));

    // Hold X: home the pivot. Hold Start: home the hood.
    operator.faceLeft().whileTrue(superstructure.homePivot());
    operator.start().whileTrue(superstructure.homeHood());
  }

  /** Logs numbers that are useful on a dashboard. Called every loop. */
  public void logDashboard() {
    Logger.recordOutput("Dashboard/HubDistance", FieldConstants.getHubDistance(drive.getPose()));
    Logger.recordOutput("Dashboard/AimedAtHub", DriveCommands.isAimedAtHub(drive));
  }

  // Used by the tests
  Drive getDrive() {
    return drive;
  }

  Intake getIntake() {
    return intake;
  }

  Shooter getShooter() {
    return shooter;
  }

  Superstructure getSuperstructure() {
    return superstructure;
  }

  /** Returns the auto picked on the Driver Station. */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
