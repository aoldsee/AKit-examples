package first.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.SignalLogger;
import first.robot.sim.SimWorld;
import org.junit.jupiter.api.AfterAll;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Tag;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;

/** Runs the elevator's sim IO against ElevatorSim in real time, through the real scheduler. */
@Tag("sim")
class ElevatorSimTest {
  private static SimWorld simWorld;
  private static Elevator elevator;
  private static final Scheduler scheduler = Scheduler.getDefault();

  @BeforeAll
  static void setup() {
    HAL.initialize();
    SignalLogger.enableAutoLogging(false);
    simWorld = new SimWorld();
    var elevatorSim = new ElevatorSim();
    simWorld.add("Elevator", elevatorSim);
    elevator = new Elevator(new ElevatorIOTalonFXSim(elevatorSim));
    elevator.setDefaultCommand(elevator.hold());
    simWorld.start();
    // Start disabled, like a real robot. Enabling happens in the test, after the elevator has had
    // a few cycles to report where it is.
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @AfterAll
  static void teardown() {
    simWorld.close();
  }

  private static void run(double seconds) throws InterruptedException {
    long end = System.nanoTime() + (long) (seconds * 1e9);
    while (System.nanoTime() < end) {
      DriverStationSim.notifyNewData();
      elevator.periodic();
      scheduler.run();
      Thread.sleep(20);
    }
  }

  /** Runs goTo, checks it finished on its own, then checks the default command holds the height. */
  private static void goToAndHold(double heightMeters) throws InterruptedException {
    Command command = elevator.goTo(heightMeters);
    scheduler.schedule(command);
    // Worst case is the full 1.15 m at 1.8 m/s with 8 m/s^2 ramps, under 1 s.
    run(2.0);
    assertFalse(scheduler.isScheduledOrRunning(command), "goTo should finish once at the goal");

    run(1.0);
    System.out.printf(
        "SIMTEST elevator goal %.3f m, holding at %.3f m%n",
        heightMeters, elevator.getHeightMeters());
    assertEquals(heightMeters, elevator.getHeightMeters(), 0.01, "hold error in meters");
  }

  @Test
  void homesAtBootThenReachesPresetsAndHolds() throws InterruptedException {
    run(0.5);
    // Powers on resting at the bottom, so the bottom switch homes it before it ever enables.
    assertTrue(elevator.isHomed(), "homed from the bottom switch while disabled");
    assertEquals(0.0, elevator.getHeightMeters(), 0.005, "starting height");

    DriverStationSim.setEnabled(true);
    run(0.5);
    goToAndHold(ElevatorConstants.HIGH_METERS);
    goToAndHold(ElevatorConstants.MID_METERS);
    goToAndHold(ElevatorConstants.STOWED_METERS);

    // Homing from partway up: drives down onto the switch and re-homes there.
    goToAndHold(ElevatorConstants.MID_METERS);
    Command home = elevator.home();
    scheduler.schedule(home);
    // 0.6 m at about 0.4 m/s.
    run(2.5);
    assertFalse(scheduler.isScheduledOrRunning(home), "homing should finish at the switch");
    assertTrue(elevator.isHomed());
    assertEquals(0.0, elevator.getHeightMeters(), 0.015, "height after homing");
  }
}
