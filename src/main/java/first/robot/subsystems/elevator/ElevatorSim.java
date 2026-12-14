package first.robot.subsystems.elevator;

import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.S1StateValue;
import com.ctre.phoenix6.signals.S2StateValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.CANdiSimState;
import com.ctre.phoenix6.sim.TalonFXSimState;
import com.ctre.phoenix6.sim.TalonFXSimState.MotorType;
import first.robot.sim.PhoenixSimUtil;
import first.robot.sim.SimulatedMechanism;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.system.Models;

/**
 * Physics for the elevator, built from its characterization constants in ElevatorConstants, the
 * same ones the gains use. Joins through {@link ElevatorIOTalonFXSim}.
 *
 * <p>In a characterized model, gravity and friction are both just voltages. Holding the carriage
 * still takes kG volts at any height, so gravity acts like a steady kG volts pushing down, and
 * friction swallows the first kS volts. What's left goes to kV and kA, which set how fast the
 * carriage speeds up. WPILib's ElevatorSim handles that part and the hard stops.
 */
public class ElevatorSim implements SimulatedMechanism {
  // FUDGE: real gravity compared with the configured kG. At 1.0 they match. A real carriage
  // rarely matches its constants exactly: a game piece in the intake, or an extra bracket, makes
  // it heavier than kG expects. Try 1.5 and watch how far the carriage holds below its goal, then
  // lower kP to see how much of that kP was hiding.
  private static final double FUDGE_GRAVITY_SCALE = 1.0;

  // ElevatorSim only uses this for its own current estimate, which goes unused: battery current
  // comes from Phoenix's motor model instead (see update).
  private static final DCMotor BOTH_MOTORS =
      new DCMotor(
          ElevatorConstants.MOTOR.nominalVoltage,
          ElevatorConstants.MOTOR.stallTorque,
          ElevatorConstants.MOTOR.stallCurrent,
          ElevatorConstants.MOTOR.freeCurrent,
          ElevatorConstants.MOTOR.freeSpeed,
          ElevatorConstants.MOTOR_COUNT);

  private final org.wpilib.simulation.ElevatorSim elevator =
      new org.wpilib.simulation.ElevatorSim(
          // The plant works in meters, so the per-drum-rotation values are divided by the
          // distance one drum rotation moves the carriage.
          Models.elevatorFromSysId(
              ElevatorConstants.KV / ElevatorConstants.METERS_PER_DRUM_ROTATION,
              ElevatorConstants.KA / ElevatorConstants.METERS_PER_DRUM_ROTATION),
          BOTH_MOTORS,
          ElevatorConstants.MIN_HEIGHT_METERS,
          ElevatorConstants.MAX_HEIGHT_METERS,
          // Gravity comes from kG below instead.
          false,
          // Starts resting on the bottom, like a real elevator at power-on.
          ElevatorConstants.MIN_HEIGHT_METERS);

  private TalonFXSimState leaderSim = null;
  private TalonFXSimState followerSim = null;
  private CANcoderSimState encoderSim = null;
  private CANdiSimState candiSim = null;

  /** Called by {@link ElevatorIOTalonFXSim}, before the SimWorld starts. */
  void attach(
      TalonFXSimState leaderSim,
      TalonFXSimState followerSim,
      CANcoderSimState encoderSim,
      CANdiSimState candiSim) {
    this.leaderSim = leaderSim;
    this.followerSim = followerSim;
    this.encoderSim = encoderSim;
    this.candiSim = candiSim;
    encoderSim.Orientation = PhoenixSimUtil.orientation(ElevatorConstants.ENCODER_DIRECTION);
    encoderSim.SensorOffset = ElevatorConstants.ENCODER_OFFSET;
    leaderSim.Orientation = PhoenixSimUtil.orientation(ElevatorConstants.LEADER_DIRECTION);
    // Mounted facing the leader, so raising the carriage spins it the other way.
    followerSim.Orientation =
        PhoenixSimUtil.orientation(
            ElevatorConstants.LEADER_DIRECTION == InvertedValue.CounterClockwise_Positive
                ? InvertedValue.Clockwise_Positive
                : InvertedValue.CounterClockwise_Positive);
    // Phoenix's sim uses the FOC motor curve because ElevatorIOTalonFX's requests enable FOC.
    leaderSim.setMotorType(MotorType.KrakenX60);
    followerSim.setMotorType(MotorType.KrakenX60);
    // Seed the sensors so the first reading matches where the model starts.
    writeSensors();
  }

  @Override
  public double update(double dtSeconds, double batteryVolts) {
    leaderSim.setSupplyVoltage(batteryVolts);
    followerSim.setSupplyVoltage(batteryVolts);
    encoderSim.setSupplyVoltage(batteryVolts);
    candiSim.setSupplyVoltage(batteryVolts);
    double gravityVolts = FUDGE_GRAVITY_SCALE * ElevatorConstants.KG;
    // Both motors apply the same voltage (the follower copies the leader), and kV and kA already
    // describe the pair working together, so one voltage drives the model.
    double netVolts = leaderSim.getMotorVoltage() - gravityVolts;
    double before = elevator.getVelocity();
    elevator.setInputVoltage(PhoenixSimUtil.applyFriction(netVolts, before, ElevatorConstants.KS));
    elevator.update(dtSeconds);
    if (PhoenixSimUtil.stoppedByFriction(
        before, elevator.getVelocity(), netVolts, ElevatorConstants.KS)) {
      elevator.setState(elevator.getPosition(), 0.0);
    }
    writeSensors();
    return leaderSim.getSupplyCurrent() + followerSim.getSupplyCurrent();
  }

  private void writeSensors() {
    double height = elevator.getPosition();
    double drumRotations = height / ElevatorConstants.METERS_PER_DRUM_ROTATION;
    double drumRotationsPerSec =
        elevator.getVelocity() / ElevatorConstants.METERS_PER_DRUM_ROTATION;
    for (var motor : new TalonFXSimState[] {leaderSim, followerSim}) {
      motor.setRawRotorPosition(drumRotations * ElevatorConstants.GEAR_RATIO);
      motor.setRotorVelocity(drumRotationsPerSec * ElevatorConstants.GEAR_RATIO);
    }
    // The real CANcoder only knows where in its turn the drum is. Phoenix's sim applies the
    // offset and wraps the absolute reading the same way.
    encoderSim.setRawPosition(drumRotations);
    encoderSim.setVelocity(drumRotationsPerSec);
    // Switches pull their pin low when pressed (see ElevatorIOTalonFX's CANdi config).
    boolean atBottom =
        height
            <= ElevatorConstants.MIN_HEIGHT_METERS + ElevatorConstants.LIMIT_SWITCH_TRAVEL_METERS;
    boolean atTop =
        height
            >= ElevatorConstants.MAX_HEIGHT_METERS - ElevatorConstants.LIMIT_SWITCH_TRAVEL_METERS;
    candiSim.setS1State(atBottom ? S1StateValue.Low : S1StateValue.High);
    candiSim.setS2State(atTop ? S2StateValue.Low : S2StateValue.High);
  }
}
