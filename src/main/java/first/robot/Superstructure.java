package first.robot;

import static first.robot.subsystems.intake.IntakeConstants.*;
import static first.robot.subsystems.shooter.ShooterConstants.*;

import first.robot.subsystems.intake.Intake;
import first.robot.subsystems.shooter.Shooter;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.AutoLogOutput;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.filter.Debouncer;

/**
 * The state machine that makes the intake and shooter work together.
 *
 * <p>There are two enums, and the difference matters:
 *
 * <ul>
 *   <li>{@link Goal} is what the operator WANTS, such as "shoot".
 *   <li>{@link State} is what the robot IS DOING, such as "spinning up, not ready to feed yet".
 * </ul>
 *
 * <p>Every loop does two steps. {@link #nextState} picks the state, then {@link #applyState} sends
 * the motor orders for that state. Each state's motor orders are all in one place, so two states
 * can't fight over a motor.
 */
public class Superstructure extends SubsystemBase {
  public enum Goal {
    IDLE,
    INTAKE,
    OUTTAKE,
    SPIN_UP, // Get ready to shoot, but don't feed yet
    SHOOT, // Speed and hood angle come from the distance to the hub
    SHOOT_MANUAL // Speed is set by the operator
  }

  public enum State {
    IDLE,
    INTAKING,
    OUTTAKING,
    SPINNING_UP,
    FEEDING
  }

  private final Intake intake;
  private final Shooter shooter;
  private final DoubleSupplier hubDistance;

  @AutoLogOutput private Goal goal = Goal.IDLE;
  @AutoLogOutput private State state = State.IDLE;
  @AutoLogOutput private PivotPosition wantedPivot = PivotPosition.UP;
  @AutoLogOutput private double manualRpm = manualStartRpm;

  /**
   * @param hubDistance Returns the distance to use in the shot tables, in meters.
   */
  public Superstructure(Intake intake, Shooter shooter, DoubleSupplier hubDistance) {
    this.intake = intake;
    this.shooter = shooter;
    this.hubDistance = hubDistance;

    // With no buttons held, nothing else needs these subsystems, so this runs
    setDefaultCommand(follow(() -> Goal.IDLE).withName("Idle"));
  }

  @Override
  public void periodic() {
    if (RobotState.isDisabled()) {
      goal = Goal.IDLE;
      state = State.IDLE;
    }
  }

  // ---------- Commands ----------

  /** Works toward a goal for as long as the command runs. */
  public Command follow(Supplier<Goal> wantedGoal) {
    return Commands.run(() -> update(wantedGoal.get()), this, intake, shooter);
  }

  /** Works toward a goal that doesn't change. */
  public Command follow(Goal wantedGoal) {
    return follow(() -> wantedGoal).withName(wantedGoal.toString());
  }

  /** Picks where the pivot goes when we aren't shooting. */
  public Command setPivot(PivotPosition position) {
    // This only changes a variable. The state machine does the moving, so nothing is required.
    return Commands.runOnce(() -> wantedPivot = position).withName("Pivot" + position);
  }

  /** Changes the manual shooting speed. */
  public Command changeManualRpm(double change) {
    return Commands.runOnce(() -> manualRpm = Math.clamp(manualRpm + change, 0.0, manualMaxRpm))
        .withName("ChangeManualRpm");
  }

  /** Pushes the pivot up until it hits the stop, then resets its angle. */
  public Command homePivot() {
    return home(
            intake::pushPivotUp,
            intake::isPivotStalled,
            intake::stopPivot,
            () -> {
              intake.finishPivotHoming();
              wantedPivot = PivotPosition.UP;
            })
        .withTimeout(3.0)
        .withName("HomePivot");
  }

  /** Pushes the hood down until it hits the stop, then resets its angle. */
  public Command homeHood() {
    return home(
            shooter::pushHoodDown,
            shooter::isHoodStalled,
            shooter::stopHood,
            shooter::finishHoodHoming)
        .withTimeout(2.0)
        .withName("HomeHood");
  }

  /**
   * Pushes a mechanism until it stalls. The angle is only reset if it really stalled. If the button
   * is let go or time runs out first, it just stops.
   */
  private Command home(Runnable push, BooleanSupplier stalled, Runnable stop, Runnable finish) {
    // Motors also draw a lot of current for a moment when they start, so wait for a steady stall
    Debouncer steadyStall = new Debouncer(0.2);
    return Commands.run(push, this, intake, shooter)
        .beforeStarting(() -> steadyStall.calculate(false))
        .until(() -> steadyStall.calculate(stalled.getAsBoolean()))
        .finallyDo((boolean interrupted) -> {
          if (interrupted) {
            stop.run();
          } else {
            finish.run();
          }
        });
  }

  // ---------- State machine ----------

  private void update(Goal newGoal) {
    goal = newGoal;
    State oldState = state;
    state = nextState(oldState, goal, shooter.isReady(), shooter.canKeepFeeding());

    // Same as 2026: when shooting ends, the intake goes down to pick up more balls
    if (isShooting(oldState) && !isShooting(state)) {
      wantedPivot = PivotPosition.DOWN;
    }
    applyState();
  }

  /**
   * Decides the next state. It only looks at what it's given, which makes it easy to test.
   *
   * @param ready The flywheels and hood have reached their targets.
   * @param canKeepFeeding The flywheels haven't slowed down too much since we started feeding.
   */
  static State nextState(State current, Goal goal, boolean ready, boolean canKeepFeeding) {
    return switch (goal) {
      case IDLE -> State.IDLE;
      case INTAKE -> State.INTAKING;
      case OUTTAKE -> State.OUTTAKING;
      case SPIN_UP -> State.SPINNING_UP;
      case SHOOT, SHOOT_MANUAL -> {
        boolean feed = current == State.FEEDING ? canKeepFeeding : ready;
        yield feed ? State.FEEDING : State.SPINNING_UP;
      }
    };
  }

  /** Sends the motor orders for the current state. */
  private void applyState() {
    switch (state) {
      case IDLE -> {
        shooter.rest();
        shooter.setKicker(false);
        intake.setIndexer(false);
        intake.setRollerVolts(0.0);
        intake.setPivot(wantedPivot);
      }
      case INTAKING -> {
        shooter.rest();
        shooter.setKicker(false);
        intake.setIndexer(false);
        intake.setRollerVolts(intakeVolts);
        intake.setPivot(wantedPivot);
      }
      case OUTTAKING -> {
        shooter.rest();
        shooter.setKicker(false);
        intake.setIndexer(false);
        intake.setRollerVolts(outtakeVolts);
        intake.setPivot(wantedPivot);
      }
      case SPINNING_UP -> {
        aimShooter();
        shooter.setKicker(false);
        intake.setIndexer(false);
        intake.setRollerVolts(0.0);
        intake.setPivot(PivotPosition.MIDDLE);
      }
      case FEEDING -> {
        aimShooter();
        shooter.setKicker(true);
        intake.setIndexer(true);
        intake.setRollerVolts(feedRollerVolts);
        intake.setPivot(PivotPosition.MIDDLE);
      }
    }
  }

  private void aimShooter() {
    if (goal == Goal.SHOOT_MANUAL) {
      shooter.aim(manualRpm, manualHoodDegrees);
    } else {
      double distance = hubDistance.getAsDouble();
      shooter.aim(rpmTable.get(distance), hoodTable.get(distance));
    }
  }

  private static boolean isShooting(State state) {
    return state == State.SPINNING_UP || state == State.FEEDING;
  }

  public State getState() {
    return state;
  }

  public boolean isFeeding() {
    return state == State.FEEDING;
  }
}
