package first.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import first.robot.Superstructure.Goal;
import first.robot.Superstructure.State;
import org.junit.jupiter.api.Test;

/** Checks the state machine's decisions without running a robot. */
class SuperstructureTest {
  @Test
  void waitsUntilReadyToFeed() {
    assertEquals(State.SPINNING_UP, Superstructure.nextState(State.IDLE, Goal.SHOOT, false, false));
    // Close to speed isn't enough to start
    assertEquals(
        State.SPINNING_UP, Superstructure.nextState(State.SPINNING_UP, Goal.SHOOT, false, true));
    assertEquals(
        State.FEEDING, Superstructure.nextState(State.SPINNING_UP, Goal.SHOOT, true, true));
  }

  @Test
  void keepsFeedingThroughASmallSlowdown() {
    assertEquals(State.FEEDING, Superstructure.nextState(State.FEEDING, Goal.SHOOT, false, true));
    assertEquals(
        State.SPINNING_UP, Superstructure.nextState(State.FEEDING, Goal.SHOOT, false, false));
  }

  @Test
  void lettingGoAlwaysStops() {
    for (State state : State.values()) {
      assertEquals(State.IDLE, Superstructure.nextState(state, Goal.IDLE, true, true));
    }
  }
}
