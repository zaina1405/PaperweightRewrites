package first.robot.commands;

import static first.robot.FieldConstants.*;

import first.robot.FieldConstants;
import first.robot.Superstructure;
import first.robot.Superstructure.Goal;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.intake.IntakeConstants.PivotPosition;
import first.robot.util.OpModeChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * The autos. Each one is a list of steps, read from top to bottom.
 *
 * <p>The points are from the 2026 PathPlanner paths, converted to the new coordinates. They're only
 * written down for the blue right side. The left side is the same with Y flipped, and red is turned
 * around by {@link DriveToPoint}.
 */
public class Autos {
  private enum Side {
    LEFT,
    RIGHT
  }

  // MEASURE: check every point on the real field at low speed before trusting it.
  // The trench is only a bit wider than the robot, so there's a point on both ends. Facing 180°
  // the whole way keeps the robot straight inside it.
  private static final Pose2d TRENCH_HUB_SIDE = new Pose2d(5.40, 3.395, Rotation2d.PI);
  private static final Pose2d TRENCH_CENTER_SIDE = new Pose2d(1.70, 3.395, Rotation2d.PI);

  // Drive along the middle of the field with the intake in front
  private static final Pose2d SWEEP_START = new Pose2d(0.47, 2.40, Rotation2d.fromDegrees(-90.0));
  private static final Pose2d SWEEP_END = new Pose2d(0.47, 0.485, Rotation2d.fromDegrees(-90.0));

  private static final Pose2d SHOOT_SPOT = facingHub(new Translation2d(5.84, 2.235));

  private static final Pose2d MIDDLE_SHOOT_SPOT = facingHub(new Translation2d(6.05, -0.06));

  // If the robot gets stuck, give up on a drive after this long and do the next step
  private static final double DRIVE_TIMEOUT = 9.0; // s, the longest drive takes about 7

  private static final double PRELOAD_SHOOT_TIME = 5.0; // s
  private static final double DOUBLE_SHOOT_TIME = 6.0; // s, from 2026
  private static final double LAST_SHOOT_TIME = 10.0; // s, from 2026

  private final Drive drive;
  private final Superstructure superstructure;

  public Autos(Drive drive, Superstructure superstructure) {
    this.drive = drive;
    this.superstructure = superstructure;
  }

  /** Adds every auto to the list on the Driver Station. */
  public void addTo(OpModeChooser<Command> chooser) {
    chooser.add("Shoot Preload (Left)", shootPreload(BLUE_START_LEFT));
    chooser.add("Shoot Preload (Middle)", backUpAndShootPreload());
    chooser.add("Shoot Preload (Right)", shootPreload(BLUE_START_RIGHT));

    chooser.add("Collect (Left)", collect(BLUE_START_LEFT, Side.LEFT));
    chooser.add("Collect (Right)", collect(BLUE_START_RIGHT, Side.RIGHT));
    chooser.add("Collect (Middle, Left Trench)", collect(BLUE_START_MIDDLE, Side.LEFT));
    chooser.add("Collect (Middle, Right Trench)", collect(BLUE_START_MIDDLE, Side.RIGHT));

    chooser.add("Collect Twice (Left)", collectTwice(BLUE_START_LEFT, Side.LEFT));
    chooser.add("Collect Twice (Right)", collectTwice(BLUE_START_RIGHT, Side.RIGHT));
  }

  // ---------- Whole autos ----------

  /** Turns in place to face the hub, then shoots. */
  private Command shootPreload(Pose2d blueStart) {
    return Commands.sequence(startAt(blueStart), aimAndShoot(PRELOAD_SHOOT_TIME))
        .withName("ShootPreload");
  }

  /**
   * Backs up, then shoots. The middle start is only 1.2 m from the hub, and the shot tables start
   * at 1.45 m, so shooting from there goes over the top.
   */
  private Command backUpAndShootPreload() {
    return Commands.sequence(
            startAt(BLUE_START_MIDDLE),
            driveTo(Side.RIGHT, MIDDLE_SHOOT_SPOT).deadlineFor(superstructure.follow(Goal.IDLE)),
            aimAndShoot(PRELOAD_SHOOT_TIME))
        .withName("ShootPreload");
  }

  /** Collects from the middle of the field, comes back and shoots everything. */
  private Command collect(Pose2d blueStart, Side side) {
    return Commands.sequence(
            startAt(blueStart),
            superstructure.setPivot(PivotPosition.DOWN),
            collectAndReturn(blueStart, side),
            aimAndShoot(LAST_SHOOT_TIME))
        .withName("Collect");
  }

  /**
   * Same as {@link #collect}, but goes back for more. At the 2026 speed limits, auto (20 s) ends
   * during the second collect. The robot then starts teleop with fuel already in it.
   */
  private Command collectTwice(Pose2d blueStart, Side side) {
    return Commands.sequence(
            startAt(blueStart),
            superstructure.setPivot(PivotPosition.DOWN),
            collectAndReturn(blueStart, side),
            aimAndShoot(DOUBLE_SHOOT_TIME),
            collectAndReturn(SHOOT_SPOT, side),
            aimAndShoot(LAST_SHOOT_TIME))
        .withName("CollectTwice");
  }

  // ---------- Steps ----------

  /** Tells the robot where it starts. The cameras correct it from there. */
  private Command startAt(Pose2d blueStart) {
    // The alliance is looked up when auto starts, not when the robot turns on
    return Commands.runOnce(() -> drive.setPose(FieldConstants.forAlliance(blueStart)), drive);
  }

  /** Goes through the trench, sweeps up fuel, and comes back through the same trench. */
  private Command collectAndReturn(Pose2d from, Side side) {
    // The side starts are already lined up with the trench, so they skip its first point
    boolean linedUp = from == BLUE_START_LEFT || from == BLUE_START_RIGHT;
    Command driveOut =
        linedUp
            ? driveTo(side, TRENCH_CENTER_SIDE, SWEEP_START, SWEEP_END)
            : driveTo(side, TRENCH_HUB_SIDE, TRENCH_CENTER_SIDE, SWEEP_START, SWEEP_END);
    return Commands.sequence(
        driveOut.deadlineFor(superstructure.follow(Goal.INTAKE)),
        driveTo(side, TRENCH_CENTER_SIDE, TRENCH_HUB_SIDE, SHOOT_SPOT)
            .deadlineFor(superstructure.follow(Goal.IDLE)));
  }

  private Command driveTo(Side side, Pose2d... rightSidePoses) {
    Pose2d[] poses = rightSidePoses.clone();
    if (side == Side.LEFT) {
      for (int i = 0; i < poses.length; i++) {
        poses[i] = flipSide(poses[i]);
      }
    }
    return new DriveToPoint(drive, poses).withTimeout(DRIVE_TIMEOUT);
  }

  /** Faces the hub, then shoots. Skipped if the robot never made it back to our side of the hub. */
  private Command aimAndShoot(double seconds) {
    return Commands.sequence(
            faceHub().until(() -> DriveCommands.isAimedAtHub(drive)).withTimeout(2.0),
            superstructure.follow(Goal.SHOOT).withTimeout(seconds).deadlineFor(faceHub()),
            superstructure.follow(Goal.IDLE).withTimeout(0.02),
            Commands.runOnce(drive::stop, drive))
        .onlyIf(() ->
            Math.abs(drive.getPose().getX()) > BLUE_HUB.getX()
                && drive.getPose().getX() > 0.0 == FieldConstants.isBlue());
  }

  private Command faceHub() {
    return DriveCommands.aimAtHub(drive, () -> 0.0, () -> 0.0);
  }

  // ---------- Geometry ----------

  /** Flips a position between the left and right side of the field. */
  private static Pose2d flipSide(Pose2d pose) {
    return new Pose2d(pose.getX(), -pose.getY(), pose.getRotation().unaryMinus());
  }

  private static Pose2d facingHub(Translation2d spot) {
    Translation2d toHub = BLUE_HUB.minus(spot);
    return new Pose2d(spot, new Rotation2d(Math.atan2(toHub.getY(), toHub.getX())));
  }
}
