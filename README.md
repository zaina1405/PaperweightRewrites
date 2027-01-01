# PaperweightRewrites

The code for our 2026 robot, rewritten for WPILib 2027 on Systemcore. It uses commands and a state
machine instead of one big loop. The swerve code is the same as in
[Swerve27](https://github.com/zaina1405/Swerve27), which is based on Team 6328's AdvantageKit
template.

WPILib 2027 is still a **beta**, so some names may change before the season.

## How it works

```
buttons -> commands -> Superstructure -> Intake and Shooter -> motors
```

| File | What it does |
|---|---|
| `RobotContainer` | Which button runs which command. Start here. |
| `Superstructure` | The state machine. Decides what the intake and shooter do together. |
| `commands/Autos` | The autos, as lists of steps. |
| `commands/DriveToPoint` | Drives the robot through a list of points. |
| `sim/FuelSim` | Pretend balls for the simulation. Never runs on the real robot. |
| `RobotModel` | Where the moving parts are on the 3D model. |
| `CanBuses` | Which CAN port everything is plugged into. |
| `FieldConstants` | Where the hub and starting spots are. |
| `subsystems/shooter` | Flywheels, kicker and hood. |
| `subsystems/intake` | Rollers, pivot and indexer. |
| `subsystems/drive` | Swerve. |
| `subsystems/vision` | Limelight AprilTags. |

Each subsystem folder has the same files, here for the shooter:

- `ShooterConstants`: every number. Edit this to tune.
- `Shooter`: what it can do, such as "aim" or "turn the kicker on".
- `ShooterIO`: the list of hardware actions.
- `ShooterIOReal` and `ShooterIOSim`: those actions on real motors, and on fake ones.

### The state machine

The operator sets a **goal** (what they want). The robot has a **state** (what it's doing).

| State | Flywheels and hood | Kicker and indexer | Rollers | Pivot |
|---|---|---|---|---|
| `IDLE` | Off, hood down | Off | Off | Where the D-pad put it |
| `INTAKING` | Off, hood down | Off | In | Where the D-pad put it |
| `OUTTAKING` | Off, hood down | Off | Out | Where the D-pad put it |
| `SPINNING_UP` | On | Off | Off | Middle |
| `FEEDING` | On | On | Slow in | Middle |

A moving robot throws the ball along with it, so `MovingShot` aims a bit to the other side of the hub.
Standing still, it aims straight at it. Film a shot to check `flightTimeTable` in `ShooterConstants`.

Holding shoot goes to `SPINNING_UP`, then to `FEEDING` once the flywheels and hood are ready. When
shooting ends, the pivot goes down.

## Autos

The autos use drive to point instead of PathPlanner. Every loop, the robot looks at where it is and
steers for the next point, so a bump or a camera correction doesn't throw it off. It can't see
obstacles, so points have to lead it around them.

| Auto | What it does | Shooting starts, in simulation |
|---|---|---|
| Shoot Preload | Turns to the hub and shoots. The middle one backs up first, it starts too close | 2 to 3 s |
| Collect | Trench, sweep the middle, same trench, shoot | 11 s, or 14 s from the middle |
| Collect Twice | The same, then goes back for more | 11 s, second load at 29 s |
| Three Swipes | Trench, sweep, back over the bump, shoot while creeping to the trench, straight back out. Three times | 6 s, 15 s and 24 s |

Auto is 20 seconds, so at the current speed limits Collect Twice ends while it's collecting its
second load. Those limits are from 2026 and are at the top of `DriveToPoint`.

**Three Swipes** never stops. In simulation it has scored 34 at the end of auto, with 29 more in the
hopper from the third swipe. It drives up to 3.5 m/s instead of 2.35, and it relies on the cameras,
because wheels slip on the bump and then odometry is off. The simulation doesn't know the bump is
there. Before running it for real:

1. Drive over the bump by hand, turned 45 degrees with the intake at middle. Check that nothing hits.
2. Set `FAST_SPEED`, `SWEEP_SPEED` and `BUMP_SPEED` in `Autos` to 1.0 and run it with the field clear.
3. Raise them a bit at a time.

To change an auto, edit the points at the top of `Autos`. Only the blue right side is written down.
The left side and red are calculated from it.

## CAN wiring

Everything is on one CAN line (`CAN_S0`) by default. To give the drive, shooter and intake their own
lines, set `SEPARATE_BUSES` to `true` in `CanBuses`. That's the only change needed.

| Device | ID | Device | ID |
|---|---|---|---|
| Drive FL, FR, BL, BR | 31, 32, 34, 33 | Kicker | 41 |
| Steering FL, FR, BL, BR | 21, 22, 24, 23 | Flywheels L1, L2, R1, R2 | 42, 43, 44, 45 |
| Pigeon 2 | 9 | Hood | 46 |
| Intake rollers | 51 | Indexer | 52 |
| Intake pivot | 53 | | |

## Controls

| Driver (port 0) | |
|---|---|
| Left stick, right stick | Drive, turn |
| Hold right bumper | Keep aiming at the hub, also while driving |
| Hold A | Face straight away from our driver station |
| X | Lock the wheels |
| B | Reset "forward". Press it with the robot facing straight away from you |

| Operator (port 1) | |
|---|---|
| Hold right trigger | Shoot, using the distance to the hub |
| Hold B with right trigger | Shoot at the manual speed |
| Y, A | Manual speed up, down by 50 rpm |
| Hold left trigger, left bumper | Intake, spit out |
| D-pad up, left, down | Pivot up, middle, down |
| Hold X | Home the pivot |
| Hold Start | Home the hood |

In the simulation, one controller is enough. If nothing is in `Joystick[1]`, the driver also gets the
operator's triggers, left bumper and D-pad. Press D-pad down first to lower the intake.

The wheels also lock by themselves while feeding, if the driver isn't driving or aiming.

## Run it without a robot

You need the WPILib 2027 beta, which includes Java 25.

- `./gradlew test` runs the whole robot in simulation and checks that it does the right things.
- `./gradlew run` starts the simulation. Connect AdvantageScope to watch it.

### See our real robot in AdvantageScope

The `advantagescope` folder has Paperweight's CAD, split so the intake, hopper and hood move.

1. In AdvantageScope, click **App > Use Custom Assets Folder** and pick the `advantagescope` folder.
2. Start the simulation and connect with **File > Connect to Simulator**.
3. Open a **3D Field** tab and drag `Odometry/Robot` into **Poses**. Set its model to **Paperweight**.
4. Drag `RobotModel/Components` onto that robot, so it's listed underneath as a component.

5. Drag `FuelSim/Balls` into **Poses** too, and show it as the game piece **Fuel**. Then you can see
   the robot pick up, shoot and score. `FuelSim/Scored` and `FuelSim/Missed` count the shots.

The balls don't hit each other, the robot or the walls, and the intake never misses. Hopper size and
shooting speed are guesses at the top of `FuelSim`. The CAD is only for looking at. The simulation doesn't know its weight or what it bumps into.

## First time on the real robot

Do the swerve steps in the
[Swerve27 README](https://github.com/zaina1405/Swerve27#first-time-on-the-real-robot) first, and
copy the numbers into `DriveConstants` here. Then, with the robot on blocks and hands clear:

1. **Check the wiring.** Look for disconnected alerts on the dashboard.
2. **Start position.** The hood has to be all the way down and the pivot all the way up when the
   robot turns on. They don't have absolute encoders, so that's how they know where they are.
3. **Pivot.** While disabled, move it by hand. `Intake/PivotDegrees` must go down as it lowers.
   Then try the D-pad. Tune `pivotKp` and the speed limits.
4. **Hood.** Check that `Shooter/HoodDegrees` goes up as the hood rises. REVLib 2027 changed its
   units, so the gains were converted from 2026. Be ready to disable.
5. **Homing.** Try X and Start. If it stops too early or too late, change the homing current.
6. **Flywheels.** Hold B and the right trigger. All four must spin the right way.
7. **Cameras.** Set the names and positions in `VisionConstants`.
8. **Autos.** Set `MAX_SPEED` in `DriveToPoint` to 0.5 and run one with the field clear. Watch
   `DriveToPoint/Points` and the robot in AdvantageScope. Check the trench first: there's about
   20 cm on each side with bumpers. Then raise the speed.
9. **Shot tables.** Shoot from measured distances and update the tables in `ShooterConstants`.

Search for `MEASURE` to find every number that needs checking.

## Not here yet

- The climber. The 2026 code had a CAN ID for it (61) but no code.

## License

Our code is under the MIT license in `LICENSE`. The parts from Team 6328 and WPILib keep their own
BSD licenses, in `AdvantageKit-License.md` and `WPILib-License.md`.
