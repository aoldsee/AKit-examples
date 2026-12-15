package first.robot.subsystems.elevator;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Scheduler;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Checks Elevator's rules with a fake IO: the test decides where the carriage "is" and what the
 * switches and drum encoder read, and records what Elevator tells the motors. Compare with
 * ElevatorSimTest, which runs real physics in real time to check the carriage actually gets there.
 */
class ElevatorTest {
  private static final double CIRCUMFERENCE = ElevatorConstants.METERS_PER_DRUM_ROTATION;

  /** Reports what the test chooses and remembers the last thing it was told to do. */
  private static class FakeElevatorIO implements ElevatorIO {
    double heightMeters = 0.0;
    double velocityMetersPerSec = 0.0;
    double drumRotations = 0.0;
    boolean bottomPressed = false;
    boolean encoderConnected = true;
    boolean rebooted = false;
    Double commandedHeight = null;
    Double commandedVolts = null;
    Double resetTo = null;
    Gains sentGains = null;

    @Override
    public void updateInputs(ElevatorIOInputs inputs) {
      inputs.leaderConnected = true;
      inputs.followerConnected = true;
      inputs.encoderConnected = encoderConnected;
      inputs.candiConnected = true;
      inputs.heightMeters = heightMeters;
      inputs.velocityMetersPerSec = velocityMetersPerSec;
      inputs.leaderRebooted = rebooted;
      rebooted = false;
      inputs.drumRotations = drumRotations;
      inputs.bottomLimitPressed = bottomPressed;
    }

    @Override
    public void setHeight(double heightMeters) {
      commandedHeight = heightMeters;
      commandedVolts = null;
    }

    @Override
    public void setVoltage(double volts) {
      commandedVolts = volts;
      commandedHeight = null;
    }

    @Override
    public void resetHeight(double heightMeters) {
      resetTo = heightMeters;
      this.heightMeters = heightMeters;
    }

    @Override
    public void setGains(Gains gains) {
      sentGains = gains;
    }

    /** Puts the carriage on the bottom stop, stopped, with the switch pressed. */
    void restAtBottom(double drumRotations) {
      this.drumRotations = drumRotations;
      velocityMetersPerSec = 0.0;
      bottomPressed = true;
    }

    /** Somewhere up the elevator, switch released. */
    void raiseTo(double heightMeters) {
      this.heightMeters = heightMeters;
      drumRotations = (heightMeters / CIRCUMFERENCE) % 1.0;
      bottomPressed = false;
    }

    void forget() {
      commandedHeight = null;
      commandedVolts = null;
      resetTo = null;
    }
  }

  private static final Scheduler scheduler = Scheduler.getDefault();
  private static final FakeElevatorIO io = new FakeElevatorIO();
  // One Elevator for the whole class: its alerts are registered by name and can't be created
  // twice.
  private static Elevator elevator;

  @BeforeAll
  static void setup() {
    HAL.initialize();
    elevator = new Elevator(io);
    elevator.setDefaultCommand(elevator.hold());
    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
    DriverStationSim.setDsAttached(true);
  }

  /**
   * Back to an un-homed elevator, as at power-on, carriage somewhere up the travel. A reported
   * Talon reboot is the one thing that makes Elevator forget its height.
   */
  @BeforeEach
  void powerOn() {
    scheduler.cancelAll();
    setEnabled(false);
    io.encoderConnected = true;
    io.raiseTo(0.7);
    io.rebooted = true;
    loop();
    io.forget();
  }

  /** One robot loop: read inputs, then run commands. */
  private static void loop() {
    DriverStationSim.notifyNewData();
    elevator.periodic();
    scheduler.run();
  }

  private static void setEnabled(boolean enabled) {
    DriverStationSim.setEnabled(enabled);
    loop();
  }

  @Test
  void bootingAtTheBottomHomesFromTheDrumEncoder() {
    // Power-on count is wherever the motor happened to be; the encoder says 3% into the turn.
    io.heightMeters = 0.5;
    io.restAtBottom(0.03);
    loop();

    assertTrue(elevator.isHomed());
    assertEquals(0.03 * CIRCUMFERENCE, io.resetTo, 1e-9);
  }

  @Test
  void aDisconnectedEncoderCannotHome() {
    io.encoderConnected = false;
    io.restAtBottom(0.03);
    loop();
    assertFalse(elevator.isHomed(), "a stale reading could be anything");

    io.encoderConnected = true;
    loop();
    assertTrue(elevator.isHomed(), "homes once the encoder is back");
  }

  @Test
  void anEncoderJustShortOfAFullTurnReadsJustBelowZero() {
    // A slightly-off offset at the bottom. Taken at face value it would put the carriage nearly a
    // full drum turn up.
    assertEquals(-0.02 * CIRCUMFERENCE, Elevator.heightFromDrumEncoder(0.98), 1e-9);
    assertEquals(0.02 * CIRCUMFERENCE, Elevator.heightFromDrumEncoder(0.02), 1e-9);
  }

  @Test
  void unhomedElevatorHoldsWithMotorsOff() {
    io.raiseTo(0.7);
    loop();
    setEnabled(true);
    loop();

    assertFalse(elevator.isHomed());
    assertNull(io.commandedHeight);
    assertEquals(0.0, io.commandedVolts);
    assertTrue(elevator.isRaised(), "unknown height counts as raised");
  }

  @Test
  void goToHomesFirstWhenNeeded() {
    io.raiseTo(0.7);
    setEnabled(true);
    var command = elevator.goTo(ElevatorConstants.MID_METERS);
    scheduler.schedule(command);
    loop();
    assertEquals(ElevatorConstants.HOMING_VOLTS, io.commandedVolts, "drives down to find bottom");

    io.restAtBottom(0.04);
    io.heightMeters = 0.3; // the motor's count drifted; the encoder will correct it
    loop();
    assertTrue(elevator.isHomed());
    assertEquals(0.04 * CIRCUMFERENCE, io.resetTo, 1e-9);

    loop();
    assertEquals(ElevatorConstants.MID_METERS, io.commandedHeight, 1e-9, "then goes to the goal");
    assertTrue(scheduler.isScheduledOrRunning(command));
  }

  @Test
  void stowRestsAtTheTrueBottomNotTheDriftedCount() {
    setEnabled(true);
    var command = elevator.stow();
    scheduler.schedule(command);
    loop();
    assertEquals(ElevatorConstants.HOMING_VOLTS, io.commandedVolts, "not homed: drives down");

    // The motor's count says 30 cm; the encoder, read at the switch, says 0.5 cm.
    io.heightMeters = 0.3;
    io.restAtBottom(0.005 / CIRCUMFERENCE);
    loop();
    assertFalse(scheduler.isScheduledOrRunning(command), "finished once homed");
    assertEquals(0.005, elevator.getGoalMeters(), 1e-9);

    loop();
    assertEquals(0.0, io.commandedVolts, "rests on the stop, motors off");
  }

  @Test
  void stowFromAKnownHeightMovesQuicklyThenRehomes() {
    io.restAtBottom(0.0);
    loop();
    io.raiseTo(0.8);
    loop();
    setEnabled(true);

    var command = elevator.stow();
    scheduler.schedule(command);
    loop();
    assertEquals(
        ElevatorConstants.SOFT_MIN_HEIGHT_METERS, io.commandedHeight, 1e-9, "profiled move down");

    io.raiseTo(ElevatorConstants.SOFT_MIN_HEIGHT_METERS);
    loop();
    assertEquals(ElevatorConstants.HOMING_VOLTS, io.commandedVolts, "then gently onto the switch");
    assertFalse(elevator.isHomed(), "must see the switch again");

    io.restAtBottom(0.002 / CIRCUMFERENCE);
    loop();
    assertTrue(elevator.isHomed());
    assertFalse(scheduler.isScheduledOrRunning(command));
  }

  @Test
  void homingWaitsForTheCarriageToStop() {
    io.restAtBottom(0.01);
    io.velocityMetersPerSec = -0.3;
    loop();
    assertFalse(elevator.isHomed(), "an old encoder reading is off while moving");

    io.velocityMetersPerSec = 0.0;
    loop();
    assertTrue(elevator.isHomed());
  }

  @Test
  void aTalonRebootForgetsTheHeight() {
    io.restAtBottom(0.0);
    loop();
    io.raiseTo(0.6);
    setEnabled(true);
    var command = elevator.goTo(ElevatorConstants.HIGH_METERS);
    scheduler.schedule(command);
    loop();
    assertEquals(ElevatorConstants.HIGH_METERS, io.commandedHeight, 1e-9);

    // A brownout reboots the leader; its count restarts from zero.
    io.rebooted = true;
    io.heightMeters = 0.0;
    loop();
    assertFalse(elevator.isHomed());
    assertEquals(ElevatorConstants.HOMING_VOLTS, io.commandedVolts, "re-finds the bottom first");
    assertTrue(scheduler.isScheduledOrRunning(command), "then carries on to the goal");
  }

  @Test
  void homingGivesUpIfTheSwitchNeverCloses() {
    SimHooks.pauseTiming();
    try {
      io.raiseTo(0.7);
      setEnabled(true);
      var command = elevator.stow();
      scheduler.schedule(command);
      loop();
      SimHooks.stepTiming(ElevatorConstants.HOMING_TIMEOUT_SECONDS + 0.1);
      loop();

      assertFalse(scheduler.isScheduledOrRunning(command));
      assertFalse(elevator.isHomed());
      assertEquals(0.0, io.commandedVolts);
    } finally {
      SimHooks.resumeTiming();
    }
  }

  @Test
  void everyStopOnTheBottomSwitchRehomes() {
    io.restAtBottom(0.03);
    loop();
    io.raiseTo(0.8);
    loop();
    io.forget();

    // The motor lost some counts on the way down: it thinks the carriage is 5 cm up.
    io.heightMeters = 0.05;
    io.restAtBottom(0.01);
    loop();
    assertEquals(0.01 * CIRCUMFERENCE, io.resetTo, 1e-9);

    // Staying pressed doesn't re-send it every loop.
    io.forget();
    loop();
    assertNull(io.resetTo);
  }

  @Test
  void enablingOnTheBottomStopDoesNotLiftTheCarriage() {
    io.restAtBottom(0.0);
    loop();
    setEnabled(true);
    loop();

    // Below the soft limit, holding means letting it rest, not driving up to the soft limit.
    assertNull(io.commandedHeight);
    assertEquals(0.0, io.commandedVolts);
  }

  @Test
  void enablingHoldsWhereTheCarriageIsNow() {
    io.restAtBottom(0.0);
    loop();
    // Someone pushed the carriage up by hand while disabled.
    io.raiseTo(0.4);
    loop();
    setEnabled(true);
    loop();

    assertEquals(0.4, io.commandedHeight, 1e-9);
  }

  @Test
  void goToFinishesOnArrivalAndKeepsHolding() {
    io.restAtBottom(0.0);
    loop();
    setEnabled(true);

    var command = elevator.goTo(ElevatorConstants.HIGH_METERS);
    scheduler.schedule(command);
    loop();
    assertEquals(ElevatorConstants.HIGH_METERS, io.commandedHeight, 1e-9);
    assertTrue(scheduler.isScheduledOrRunning(command), "still traveling");

    io.raiseTo(ElevatorConstants.HIGH_METERS);
    loop();
    loop();
    assertFalse(scheduler.isScheduledOrRunning(command), "finished once there");

    // The default hold command takes over and keeps the same goal.
    io.forget();
    loop();
    assertEquals(ElevatorConstants.HIGH_METERS, io.commandedHeight, 1e-9);
  }

  @Test
  void goalsPastTheSoftLimitsAreClamped() {
    io.restAtBottom(0.0);
    loop();
    setEnabled(true);
    scheduler.schedule(elevator.goTo(5.0));
    loop();

    assertEquals(ElevatorConstants.SOFT_MAX_HEIGHT_METERS, io.commandedHeight, 1e-9);
  }

  @Test
  void unchangedGainsAreNotResent() {
    loop();
    loop();
    // Re-sending gains every loop would block on the CAN bus each time.
    assertNull(io.sentGains);
  }

  @Test
  void raisedOnlyAboveTheThreshold() {
    io.restAtBottom(0.0);
    loop();
    assertFalse(elevator.isRaised());

    io.raiseTo(ElevatorConstants.RAISED_HEIGHT_METERS + 0.1);
    loop();
    assertTrue(elevator.isRaised());
  }
}
