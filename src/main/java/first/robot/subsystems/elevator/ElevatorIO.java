package first.robot.subsystems.elevator;

import first.robot.util.MotorFaults;
import org.littletonrobotics.junction.AutoLog;

/**
 * The elevator's IO layer, built the same way as {@link first.robot.subsystems.intake.IntakeIO}.
 */
public interface ElevatorIO {
  @AutoLog
  class ElevatorIOInputs {
    public boolean leaderConnected = false;
    public boolean followerConnected = false;
    public boolean encoderConnected = false;
    public boolean candiConnected = false;

    /**
     * Carriage height from the leader's own sensor. Only meaningful once Elevator has set it from
     * the drum encoder (see Elevator.isHomed); until then it counts from wherever the carriage was
     * at power-on.
     */
    public double heightMeters = 0.0;

    public double velocityMetersPerSec = 0.0;
    public double appliedVolts = 0.0;
    public double leaderCurrentAmps = 0.0;
    public double followerCurrentAmps = 0.0;
    public MotorFaults leaderFaults = MotorFaults.NONE;
    public MotorFaults followerFaults = MotorFaults.NONE;

    /**
     * Drum encoder's absolute reading, in drum rotations from 0 to 1: where in its current turn the
     * drum is, but not which turn.
     */
    public double drumRotations = 0.0;

    public boolean bottomLimitPressed = false;
    public boolean topLimitPressed = false;

    /**
     * The leader rebooted since the last loop (a brownout, say). Its position count starts over
     * then, so the height is wrong until the elevator homes again.
     */
    public boolean leaderRebooted = false;
  }

  /**
   * The gains that can change at runtime. Phoenix works in drum rotations, so these do too. Volts
   * per drum rotation of error for kP, volts per drum rotation/s of error for kD, volts for kG, and
   * drum rotations/s and rotations/s^2 for cruise velocity and acceleration (the limits of the
   * Talon's motion profile; see ElevatorIOTalonFX).
   */
  record Gains(double kP, double kD, double kG, double cruiseVelocity, double acceleration) {}

  default void updateInputs(ElevatorIOInputs inputs) {}

  /** Sends new gains to the motor controller. Called only when a value changes. */
  default void setGains(Gains gains) {}

  /**
   * Moves the carriage to a height. The control loop runs on the leader Talon, not in robot code:
   * it plans a smooth move, then runs PID plus a gravity feedforward to follow it.
   */
  default void setHeight(double heightMeters) {}

  /**
   * Open loop, no gravity compensation. Ignores the soft limits, which mean nothing until the
   * elevator is homed; the limit switches still stop it at either end.
   */
  default void setVoltage(double volts) {}

  /** Tells the leader where the carriage is now, without moving it. */
  default void resetHeight(double heightMeters) {}
}
