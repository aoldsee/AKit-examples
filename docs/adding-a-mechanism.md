# Adding a mechanism

A checklist for adding a new part of the robot, like a shooter or a climber. The elevator is the worked example, since it uses every piece. The intake has the same pieces with much less in each, so it's the easier one to copy from. [How the code works](how-it-works.md) explains the split into a mechanism class and an IO.

Each mechanism gets its own folder under `subsystems/`. The files, in the order to write them:

## 1. Constants: `ElevatorConstants`

CAN bus and IDs, motor directions, the motor model (`MOTOR`, a WPILib `DCMotor`), gear ratio, sizes, presets, and gains. Copy `IntakeConstants` and change every value. `ElevatorConstants` also shows how to work out starting feedforward gains from the motor model and the mass.

Watch for CAN IDs that are already taken. IDs only need to be unique per bus, but the elevator and intake share `CAN_S1` (IDs 14 to 18), so check every constants file on the same bus.

## 2. The IO interface: `ElevatorIO`

An `@AutoLog` inputs class with everything read from the hardware, and one method for each thing the mechanism can tell the hardware to do (`setHeight`, `setVoltage`, `resetHeight`, `setGains`). Every method gets an empty `default` body, which is what lets replay use `new ElevatorIO() {}`.

Log raw readings. `drumRotations` is the encoder's reading as-is, and `Elevator` turns it into a height. If the IO did that, replay couldn't rerun it (see [Rules for staying replayable](logs-and-replay.md#rules-for-staying-replayable)).

## 3. The real IO: `ElevatorIOTalonFX`

The constructor creates and configures the devices (each config applied with `tryUntilOk`) and looks up the status signals the inputs need. `updateInputs` refreshes them and copies them into the inputs, and the other methods send control requests. The devices are `protected` so the sim subclass can reach them.

The usual mistake here is a signal without a rate. `setUpdateFrequencyForAll` sets a rate for each signal the code reads, then `optimizeBusUtilizationForAll` turns off every frame that wasn't given one. A signal left out of the first call stops updating.

## 4. Simulation: `ElevatorSim` and `ElevatorIOTalonFXSim`

`ElevatorSim` is the physics. It implements `SimulatedMechanism`, whose `update(dtSeconds, batteryVolts)` reads what the simulated motors are applying, steps a model forward, writes the results into the simulated sensors, and returns the current drawn. The model can come from WPILib: `ElevatorSim` wraps WPILib's own `ElevatorSim`, and `IntakeSim` uses a `DCMotorSim`.

`ElevatorIOTalonFXSim` extends the real IO and only adds a constructor that hands the simulated devices (`leader.getSimState()` and so on) to `ElevatorSim.attach`.

Register the model in `RobotContainer`'s SIM branch:

```java
var elevatorSim = new ElevatorSim();
simWorld.add("Elevator", elevatorSim);
elevator = new Elevator(new ElevatorIOTalonFXSim(elevatorSim));
```

`simWorld.add` has to come before `simWorld.start()` at the end of the branch; the list isn't safe to change once it's running. The name labels the mechanism's current in the log (`RealOutputs/Sim/Battery/CurrentAmps/Elevator`).

## 5. The mechanism: `Elevator`

It `implements Mechanism` (from Commands v3) and takes the IO in its constructor. `periodic()` starts with the same two lines in every mechanism:

```java
io.updateInputs(inputs);
Logger.processInputs("Elevator", inputs);
```

After that comes everything that depends on the inputs (for the elevator, homing), then the alerts and the Mechanism2d drawing. Commands are methods built with `run(...)` or `runRepeatedly(...)`; see [Commands v3](commands.md). Gains meant for live tuning are `TunableNumber`s, sent to the IO only when one changes (see `appliedGains`).

Two mistakes are easy to make. Reading anything except `inputs` here breaks replay. And when copying from another mechanism, the `processInputs` key, the Alert group and names, and the `TunableNumber` keys all need new names. Alerts are registered by name and can't be created twice.

## 6. `RobotContainer`

Add a field, then build the mechanism in all three branches of the constructor's `switch`: the real IO for REAL, the sim model and sim IO for SIM, and an empty IO (`new ElevatorIO() {}`) for replay. Then call `elevator.periodic()` from `RobotContainer.periodic()`, and pass the mechanism to `Controls.bind`.

The fields are `final`, so Java won't compile if a branch leaves the mechanism out. Nothing catches a missing `periodic()` call, though: the inputs stay at their defaults, and the mechanism quietly acts on zeros.

## 7. `Controls`

Set the default command, then bind buttons:

```java
elevator.setDefaultCommand(elevator.hold());
teleop(driver.dpadUp()).onTrue(elevator.goTo(ElevatorConstants.HIGH_METERS));
```

The default command should tell the motors something every loop. A Talon keeps following its last request, so without `Intake.hold` the rollers would keep spinning after `Intake.intake` finished. Wrap every button in `teleop(...)`, so a button press can't cancel an auto (the comment at the top of `bind` explains why).

## 8. Tests

A fast unit test, like `ElevatorTest`, uses a fake IO: a small class implementing `ElevatorIO` that reports whatever the test sets and remembers what it was told. Each test sets up a situation, runs a few loops (`periodic()`, then `scheduler.run()`), and checks what the mechanism commanded. `SimHooks.pauseTiming` and `stepTiming` jump the clock forward for timeouts.

A sim test, like `ElevatorSimTest`, builds a `SimWorld` with just this mechanism's model and sim IO, and runs it in real time to check the mechanism really gets where it's sent. Tag it `@Tag("sim")` so `./gradlew unitTest` skips it.

Because of the Alert rule, both create the mechanism once, in `@BeforeAll`. `ElevatorTest.powerOn` resets it before each test instead, by reporting a Talon reboot. [Tests](testing.md) covers running them.

[Back to the README](../README.md)
