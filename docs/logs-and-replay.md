# Logs and replay

## What to look at

Connect AdvantageScope to the simulator (**File > Connect to Simulator**) or open a log (**File > Open Log**). Values under `RealOutputs/` are what the code worked out; the others are raw sensor readings. ("Real" is AdvantageKit's name for "this run", as opposed to a replay, so it's used in the simulator too.)

| What | Where in AdvantageScope |
|---|---|
| Robot on the field | 2D or 3D Field tab: `RealOutputs/Odometry/Robot` |
| Swerve wheels | Swerve tab: `RealOutputs/SwerveStates/Measured` and `SetpointsOptimized` |
| The elevator | Mechanism tab: `RealOutputs/Elevator/Mechanism2d` (measured height and goal, as two bars side by side) |
| Whether the elevator knows its height | `RealOutputs/Elevator/Homed`, and the limit switches at `Elevator/BottomLimitPressed` and `TopLimitPressed` |
| A trajectory being followed | Field tab: `RealOutputs/FollowTrajectory/Trajectory` (the whole path) and `Target` (where the robot should be now). Graph `PositionError` to see how well it keeps up |
| Where the sim robot *really* is | Field tab, drag `RealOutputs/Sim/TruePose` onto the field and pick "Ghost" |
| Game piece in the intake | `RealOutputs/Intake/HasPiece`, and the raw sensor at `Intake/SensorBlocked` |
| Battery voltage and current | `RealOutputs/Sim/Battery/Volts`, `TotalCurrentAmps`, and `CurrentAmps/Drive`, `Elevator`, ... |
| What the cameras see | 3D Field tab: `RealOutputs/Vision/Summary/RobotPosesAccepted` (pose estimates) and `RealOutputs/Vision/Camera0/TagPoses` (tags in view) |
| Why vision estimates were thrown out | `RealOutputs/Vision/Summary/Rejected/...`, one running count per reason |
| Raw sensor values | `Drive/Module0` to `Module3`, `Drive/Gyro`, `Elevator`, `Intake` |
| Motor faults since startup (brownouts, overheating, ...) | `Drive/Module0/DriveFaults` and friends, `Elevator/LeaderFaults` and `FollowerFaults`, `Intake/MotorFaults`. Any that are set also show up as alerts |

## Logs

In simulation the robot writes a log to `logs/` every run (`.wpilog` files). On a real robot they go to a USB stick. Open any log in AdvantageScope with **File > Open Log**.

To replay a log:

1. In `Constants.java`, change `SIM_MODE` to `Mode.REPLAY`.
2. Open the log to replay in AdvantageScope.
3. Run **Simulate Robot Code**, but don't tick Sim GUI this time; replay needs every simulator extension turned off. AdvantageKit picks up the log that's open in AdvantageScope.
4. Replay writes a new log ending in `_sim.wpilog`. Its `ReplayOutputs` are what the current code decides when fed the old inputs, side by side with the original `RealOutputs`.
5. Set `SIM_MODE` back to `Mode.SIM` afterward.

## Rules for staying replayable

Replay only works if the code, handed the same logged inputs, makes the same decisions. Anything a mechanism reads that didn't come through AdvantageKit is different or missing in replay, and `ReplayOutputs` drift from `RealOutputs`. These rules prevent that:

- Hardware is read only in an IO class's `updateInputs`. In replay every IO is empty (`new IntakeIO() {}` in `RobotContainer`), so a mechanism that reads a sensor or motor directly gets nothing. Anything it needs becomes a field in the `@AutoLog` inputs class.
- Everything a decision depends on comes in as an input. That covers more than sensors: NetworkTables values, files, random numbers. `VisionIOLimelight` reads the Limelight's NetworkTables entries, but it does it inside the IO, so the results are logged like any other sensor.
- Time comes from WPILib's `Timer`. AdvantageKit reads the clock once per loop, logs it, and makes `Timer.getTimestamp()` return that value. `Timer` objects (like the one in `Intake.eject`) and `Debouncer` use it too, so they see the same times in replay as in the match. `System.nanoTime()` and `Timer.getMonotonicTimestamp()` read the computer's real clock, which in replay runs as fast as the laptop can go. Outside an IO, don't base decisions on them. Inside one they're fine if the result is logged: `PhoenixOdometryThread` stamps its samples with the monotonic clock, and the stamps go into the drive's inputs.
- Dashboard values go through AdvantageKit's NetworkTables classes (`LoggedNetworkNumber`, `LoggedNetworkBoolean`, `LoggedNetworkChooser`). `TunableNumber` wraps a `LoggedNetworkNumber`, so a gain changed mid-run is in the log and replay applies it on the same loop. A plain NetworkTables subscriber would skip the log, and replay would only ever see its default.
- Filtering and other processing go in the mechanism, and the IO logs the raw reading. `Intake` debounces its beam break in `periodic()` instead of in `IntakeIOTalonFX`, so the log holds the raw `Intake/SensorBlocked` and replay reruns the debounce. The IO classes do debounce their `...Connected` flags. That's still replayable, since replay reads the debounced value from the log, but a change to that debounce can't be tried out in replay.

The first four rules decide whether replay reproduces the match at all. The last decides how much of the code replay can test changes to.

[Back to the README](../README.md)
