package first.robot.subsystems.elevator;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import org.wpilib.hardware.bus.CANPort;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.util.Units;

/**
 * Placeholder elevator: two Kraken X60s facing each other on one drum shaft, 5:1, a 1.5 in drum
 * winding the cable directly, 1.2 m of travel, and an 8 kg carriage (intake included).
 *
 * <p>Heights are meters of carriage travel, 0 at the bottom, positive is up. Phoenix works in drum
 * rotations instead (the Talon's SensorToMechanismRatio makes its position read drum rotations), so
 * the gains below are per drum rotation, and ElevatorIOTalonFX converts.
 *
 * <p>There are two kinds of sensor besides the motors. A limit switch at each end of travel is
 * wired to a CANdi, which the leader Talon uses as its limit source, so the Talon refuses to drive
 * toward a closed switch without waiting on robot code. A through-bore CANcoder on the drum shaft
 * says where in its turn the drum is. The drum turns about 10 times over full travel, so that alone
 * can't say which turn the carriage is on; Elevator reads it while the bottom switch is pressed,
 * when the carriage is known to be within its first turn.
 */
public final class ElevatorConstants {
  private ElevatorConstants() {}

  // Its own SystemCore CAN FD port, separate from the drivetrain's CAN_S0. Elevator traffic then
  // can't compete with the 250 Hz odometry signals, and a wiring fault on one bus doesn't take
  // out the other. IDs only need to be unique per bus, but continuing after the drivetrain's 1 to
  // 13 keeps them unambiguous in logs and Tuner X.
  public static final CANBus CAN_BUS = new CANBus(CANPort.CAN_S1);
  public static final int LEADER_ID = 14;
  public static final int FOLLOWER_ID = 15;
  // 16 is the intake.
  public static final int CANDI_ID = 17;
  public static final int ENCODER_ID = 18;

  /** Which spin direction of the leader counts as positive. Positive must raise the carriage. */
  public static final InvertedValue LEADER_DIRECTION = InvertedValue.CounterClockwise_Positive;

  // The follower faces the leader across the drum, so it spins the opposite way to help; its
  // Follower request is set to Opposed for that.

  /** Which way the drum encoder counts as positive. Positive must be the carriage going up. */
  public static final SensorDirectionValue ENCODER_DIRECTION =
      SensorDirectionValue.CounterClockwise_Positive;

  /**
   * Drum rotations, added to the CANcoder's raw reading by the CANcoder itself. Set it so the
   * carriage resting on the bottom stop reads 0. A reading just under 1 is fine too: Elevator
   * treats readings past half a turn as just below the bottom. Zero here because there's no
   * physical elevator to measure.
   */
  public static final double ENCODER_OFFSET = 0.0;

  /**
   * One motor's model. There are two, sharing the load. Changing motors also means changing the
   * setMotorType calls in ElevatorSim, which pick Phoenix's own model of the motor for the
   * simulated current draw.
   */
  public static final DCMotor MOTOR = DCMotor.getKrakenX60Foc(1);

  public static final int MOTOR_COUNT = 2;

  /** Motor rotations per drum rotation. */
  public static final double GEAR_RATIO = 5.0;

  public static final double DRUM_DIAMETER_METERS = Units.inchesToMeters(1.5);

  /** The cable winds straight onto the drum, so the carriage moves one circumference per turn. */
  public static final double METERS_PER_DRUM_ROTATION = Math.PI * DRUM_DIAMETER_METERS;

  public static final double CARRIAGE_MASS_KG = 8.0;

  /** Hard stops. The carriage rests on MIN_HEIGHT when stowed and at power-on. */
  public static final double MIN_HEIGHT_METERS = 0.0;

  public static final double MAX_HEIGHT_METERS = 1.2;

  /** How close to a hard stop the carriage is when its limit switch closes. */
  public static final double LIMIT_SWITCH_TRAVEL_METERS = 0.01;

  /**
   * Soft limits, kept inside the hard stops (and the switches) so the controller never drives into
   * them.
   */
  public static final double SOFT_MIN_HEIGHT_METERS = 0.02;

  public static final double SOFT_MAX_HEIGHT_METERS = MAX_HEIGHT_METERS - 0.03;

  // Presets used by bindings and autos. Stowed isn't one: Elevator.stow lowers the carriage onto
  // the bottom stop.
  public static final double MID_METERS = 0.6;
  public static final double HIGH_METERS = SOFT_MAX_HEIGHT_METERS;

  /**
   * Above this the robot's center of gravity is high enough that hard driving could tip it, so the
   * drive limits its acceleration (see Controls).
   */
  public static final double RAISED_HEIGHT_METERS = 0.3;

  /** Close enough to count as arrived. */
  public static final double AT_GOAL_TOLERANCE_METERS = 0.01;

  // Characterization: how the elevator responds to voltage, per drum rotation. These are the
  // feedforward gains, and they're also what ElevatorSim builds its model from, so after
  // characterizing the real elevator, putting the measured values here makes both the control
  // and the sim match it. Until then they're worked out from the motor model and the carriage's
  // mass. A real elevator has friction and cable stretch these don't know about.
  //
  // Holding still, a motor's voltage is current * resistance, and its current is torque / Kt.
  // Two motors split the drum's torque, and each turns GEAR_RATIO times per drum turn. So "volts
  // for a torque at the drum" is: (drum torque / motor count / gear ratio) / Kt * R.
  private static final double VOLTS_PER_DRUM_NM = MOTOR.R / (MOTOR.Kt * MOTOR_COUNT * GEAR_RATIO);
  private static final double GRAVITY = 9.81;
  private static final double DRUM_RADIUS_METERS = DRUM_DIAMETER_METERS / 2;

  /**
   * Volts to hold the carriage still: its weight pulling on the drum's radius. Unlike an arm's, it
   * doesn't change with height.
   */
  public static final double KG =
      CARRIAGE_MASS_KG * GRAVITY * DRUM_RADIUS_METERS * VOLTS_PER_DRUM_NM;

  /**
   * Volts per drum rotation/s: the back-EMF the motors make spinning GEAR_RATIO times faster. Kv is
   * in rad/s per volt, hence the 2 pi.
   */
  public static final double KV = GEAR_RATIO * 2 * Math.PI / MOTOR.Kv;

  /**
   * Volts per drum rotation/s^2. One drum rotation/s^2 accelerates the carriage at one
   * circumference per s^2, which takes mass * that much force at the drum's radius.
   */
  public static final double KA =
      CARRIAGE_MASS_KG * METERS_PER_DRUM_ROTATION * DRUM_RADIUS_METERS * VOLTS_PER_DRUM_NM;

  /** No friction in the estimate. A real elevator will measure some. */
  public static final double KS = 0.0;

  /** Volts per drum rotation of error. 1 cm of error is about 0.08 drum rotations, or 1.7 V. */
  public static final double KP = 20.0;

  public static final double KD = 0.0;

  /**
   * Drum rotations/s and rotations/s^2. 1.8 m/s is about 80% of free speed (2.3 m/s): cruising
   * takes about 9.5 V, leaving headroom for kG and a sagging battery.
   */
  public static final double CRUISE_VELOCITY = 1.8 / METERS_PER_DRUM_ROTATION;

  public static final double ACCELERATION = 8.0 / METERS_PER_DRUM_ROTATION;

  /** Starting values for the gains Elevator allows tuning live. */
  public static final ElevatorIO.Gains GAINS =
      new ElevatorIO.Gains(KP, KD, KG, CRUISE_VELOCITY, ACCELERATION);

  /** Per motor. */
  public static final double STATOR_CURRENT_LIMIT_AMPS = 60.0;

  /**
   * Volts for homing, pushing down. With gravity helping, the carriage settles at about 0.4 m/s:
   * quick enough to come down the full travel in about 3 s, slow enough to land on the bottom stop
   * gently.
   */
  public static final double HOMING_VOLTS = -2.0;

  /**
   * Homing gives up after this long without finding the bottom switch: the time to come down the
   * full travel at homing speed (volts over kV, with gravity's kG added), plus half again.
   */
  public static final double HOMING_TIMEOUT_SECONDS =
      1.5 * MAX_HEIGHT_METERS / ((-HOMING_VOLTS + KG) / KV * METERS_PER_DRUM_ROTATION);

  /**
   * Homing waits until the carriage is slower than this on the bottom switch. The encoder reading
   * is up to a status frame (20 ms) old, and at homing speed that's most of a centimeter of travel.
   * At this speed it's a fifth of a millimeter.
   */
  public static final double HOMING_STOPPED_METERS_PER_SEC = 0.01;
}
