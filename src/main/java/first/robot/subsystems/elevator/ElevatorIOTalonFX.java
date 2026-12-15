package first.robot.subsystems.elevator;

import static first.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.CANdiConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANdi;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ForwardLimitSourceValue;
import com.ctre.phoenix6.signals.ForwardLimitValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitSourceValue;
import com.ctre.phoenix6.signals.ReverseLimitValue;
import com.ctre.phoenix6.signals.S1CloseStateValue;
import com.ctre.phoenix6.signals.S1FloatStateValue;
import com.ctre.phoenix6.signals.S2CloseStateValue;
import com.ctre.phoenix6.signals.S2FloatStateValue;
import first.robot.util.MotorFaults;
import org.wpilib.math.filter.Debouncer;
import org.wpilib.units.measure.Angle;
import org.wpilib.units.measure.AngularVelocity;
import org.wpilib.units.measure.Current;
import org.wpilib.units.measure.Voltage;

/**
 * Two Talon FXs on one drum: the leader runs Motion Magic and gravity feedforward on board, and the
 * follower copies its output, mirrored, because it faces the other way. The limit switches go
 * through a CANdi that the leader watches directly, and the drum encoder is a CANcoder. {@link
 * ElevatorIOTalonFXSim} reuses all of this in simulation.
 */
public class ElevatorIOTalonFX implements ElevatorIO {
  // Protected so the sim subclass can hand these devices to its sim model.
  protected final TalonFX leader =
      new TalonFX(ElevatorConstants.LEADER_ID, ElevatorConstants.CAN_BUS);
  protected final TalonFX follower =
      new TalonFX(ElevatorConstants.FOLLOWER_ID, ElevatorConstants.CAN_BUS);
  protected final CANdi candi = new CANdi(ElevatorConstants.CANDI_ID, ElevatorConstants.CAN_BUS);
  protected final CANcoder drumEncoder =
      new CANcoder(ElevatorConstants.ENCODER_ID, ElevatorConstants.CAN_BUS);

  // Motion Magic is a motion profile that runs on the Talon itself. Given a target, the Talon
  // plans a smooth speed-up, cruise, and slow-down within the cruise velocity and acceleration
  // limits, then follows that plan instead of jumping straight at the target.
  private final MotionMagicVoltage heightRequest = new MotionMagicVoltage(0.0).withEnableFOC(true);
  private final VoltageOut voltageRequest =
      new VoltageOut(0.0).withEnableFOC(true).withIgnoreSoftwareLimits(true);

  private final StatusSignal<Angle> position;
  private final StatusSignal<AngularVelocity> velocity;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> leaderCurrent;
  private final StatusSignal<Current> followerCurrent;
  private final StatusSignal<ForwardLimitValue> topLimit;
  private final StatusSignal<ReverseLimitValue> bottomLimit;
  private final StatusSignal<Angle> drumAbsolutePosition;
  private final MotorFaults.Signals leaderFaults;
  private final MotorFaults.Signals followerFaults;

  // A single dropped frame shouldn't raise a disconnect alert.
  private final Debouncer leaderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);
  private final Debouncer followerConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);
  private final Debouncer encoderConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);
  private final Debouncer candiConnectedDebounce =
      new Debouncer(0.5, Debouncer.DebounceType.FALLING);

  public ElevatorIOTalonFX() {
    // Normally open switches wired between a signal pin and ground: released, the pin floats and
    // is pulled high; pressed, it's shorted low. S1 is the bottom switch, S2 the top.
    var candiConfig = new CANdiConfiguration();
    candiConfig.DigitalInputs.S1FloatState = S1FloatStateValue.PullHigh;
    candiConfig.DigitalInputs.S1CloseState = S1CloseStateValue.CloseWhenLow;
    candiConfig.DigitalInputs.S2FloatState = S2FloatStateValue.PullHigh;
    candiConfig.DigitalInputs.S2CloseState = S2CloseStateValue.CloseWhenLow;
    tryUntilOk(5, () -> candi.getConfigurator().apply(candiConfig, 0.25));

    var encoderConfig = new CANcoderConfiguration();
    encoderConfig.MagnetSensor.MagnetOffset = ElevatorConstants.ENCODER_OFFSET;
    encoderConfig.MagnetSensor.SensorDirection = ElevatorConstants.ENCODER_DIRECTION;
    // Report 0 to 1 rotations instead of the default -0.5 to 0.5, matching drumRotations.
    encoderConfig.MagnetSensor.AbsoluteSensorDiscontinuityPoint = 1.0;
    tryUntilOk(5, () -> drumEncoder.getConfigurator().apply(encoderConfig, 0.25));

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.MotorOutput.Inverted = ElevatorConstants.LEADER_DIRECTION;
    config.CurrentLimits.StatorCurrentLimit = ElevatorConstants.STATOR_CURRENT_LIMIT_AMPS;
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    // The follower gets the same brake mode and current limit. It ignores the rest (feedback,
    // gains, limits), since it only copies the leader's output.
    tryUntilOk(5, () -> follower.getConfigurator().apply(config, 0.25));

    // Positions read in drum rotations.
    config.Feedback.SensorToMechanismRatio = ElevatorConstants.GEAR_RATIO;

    config.Slot0 = slot0For(ElevatorConstants.GAINS);
    config.MotionMagic = motionMagicFor(ElevatorConstants.GAINS);

    // The leader reads the switches straight off the CANdi over CAN, so it refuses to drive toward
    // a closed switch without waiting on robot code. It can still drive away from one. Forward
    // (up) is the top.
    config.HardwareLimitSwitch.ForwardLimitSource = ForwardLimitSourceValue.RemoteCANdiS2;
    config.HardwareLimitSwitch.ForwardLimitRemoteSensorID = ElevatorConstants.CANDI_ID;
    config.HardwareLimitSwitch.ForwardLimitEnable = true;
    config.HardwareLimitSwitch.ReverseLimitSource = ReverseLimitSourceValue.RemoteCANdiS1;
    config.HardwareLimitSwitch.ReverseLimitRemoteSensorID = ElevatorConstants.CANDI_ID;
    config.HardwareLimitSwitch.ReverseLimitEnable = true;

    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold =
        toDrumRotations(ElevatorConstants.SOFT_MAX_HEIGHT_METERS);
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold =
        toDrumRotations(ElevatorConstants.SOFT_MIN_HEIGHT_METERS);
    tryUntilOk(5, () -> leader.getConfigurator().apply(config, 0.25));

    tryUntilOk(
        5,
        () ->
            follower.setControl(
                new Follower(ElevatorConstants.LEADER_ID, MotorAlignmentValue.Opposed)));

    // false skips the refresh Phoenix normally does on lookup. Right after startup the first status
    // frame may not have arrived, and that refresh would log a CAN error. updateInputs refreshes
    // every loop anyway.
    position = leader.getPosition(false);
    velocity = leader.getVelocity(false);
    appliedVolts = leader.getMotorVoltage(false);
    leaderCurrent = leader.getStatorCurrent(false);
    followerCurrent = follower.getStatorCurrent(false);
    topLimit = leader.getForwardLimit(false);
    bottomLimit = leader.getReverseLimit(false);
    drumAbsolutePosition = drumEncoder.getAbsolutePosition(false);

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        position,
        velocity,
        appliedVolts,
        leaderCurrent,
        followerCurrent,
        topLimit,
        bottomLimit,
        drumAbsolutePosition);
    leaderFaults = new MotorFaults.Signals(leader);
    followerFaults = new MotorFaults.Signals(follower);
    // Turns off every status frame not given an explicit rate above.
    // The CANdi is left alone: the leader needs its switch frames at full rate.
    ParentDevice.optimizeBusUtilizationForAll(leader, follower, drumEncoder);
  }

  @Override
  public void updateInputs(ElevatorIOInputs inputs) {
    var leaderStatus =
        BaseStatusSignal.refreshAll(
            position, velocity, appliedVolts, leaderCurrent, topLimit, bottomLimit);
    var followerStatus = BaseStatusSignal.refreshAll(followerCurrent);
    var encoderStatus = BaseStatusSignal.refreshAll(drumAbsolutePosition);

    inputs.leaderConnected = leaderConnectedDebounce.calculate(leaderStatus.isOK());
    inputs.followerConnected = followerConnectedDebounce.calculate(followerStatus.isOK());
    // The leader reports switch state it got from the CANdi, so a silent CANdi shows up as the
    // switches never closing. Checking the CANdi's own connection catches that.
    inputs.candiConnected = candiConnectedDebounce.calculate(candi.isConnected());
    inputs.heightMeters = toMeters(position.getValueAsDouble());
    inputs.velocityMetersPerSec = toMeters(velocity.getValueAsDouble());
    inputs.appliedVolts = appliedVolts.getValueAsDouble();
    inputs.leaderCurrentAmps = leaderCurrent.getValueAsDouble();
    inputs.followerCurrentAmps = followerCurrent.getValueAsDouble();
    inputs.leaderFaults = leaderFaults.read();
    inputs.followerFaults = followerFaults.read();
    inputs.encoderConnected = encoderConnectedDebounce.calculate(encoderStatus.isOK());
    inputs.drumRotations = drumAbsolutePosition.getValueAsDouble();
    inputs.topLimitPressed = topLimit.getValue() == ForwardLimitValue.ClosedToGround;
    inputs.bottomLimitPressed = bottomLimit.getValue() == ReverseLimitValue.ClosedToGround;
    // Clears itself once read, so it's true for just the one loop.
    inputs.leaderRebooted = leader.hasResetOccurred();
  }

  @Override
  public void setGains(Gains gains) {
    // Applying only these two groups leaves the rest of the config untouched. Each apply waits
    // for the Talon to confirm, which is fine for a rare tuning change but not for every loop.
    leader.getConfigurator().apply(slot0For(gains));
    leader.getConfigurator().apply(motionMagicFor(gains));
  }

  // Shared by the constructor and setGains, so tuned and startup gains are built the same way.
  // kS, kV, and kA come from motor physics rather than tuning, so they stay constant.
  private static Slot0Configs slot0For(Gains gains) {
    return new Slot0Configs()
        // A constant kG: the carriage weighs the same at every height.
        .withGravityType(GravityTypeValue.Elevator_Static)
        .withKG(gains.kG())
        .withKS(ElevatorConstants.KS)
        .withKV(ElevatorConstants.KV)
        .withKA(ElevatorConstants.KA)
        .withKP(gains.kP())
        .withKD(gains.kD());
  }

  private static MotionMagicConfigs motionMagicFor(Gains gains) {
    return new MotionMagicConfigs()
        .withMotionMagicCruiseVelocity(gains.cruiseVelocity())
        .withMotionMagicAcceleration(gains.acceleration());
  }

  @Override
  public void setHeight(double heightMeters) {
    leader.setControl(heightRequest.withPosition(toDrumRotations(heightMeters)));
  }

  @Override
  public void setVoltage(double volts) {
    leader.setControl(voltageRequest.withOutput(volts));
  }

  @Override
  public void resetHeight(double heightMeters) {
    leader.setPosition(toDrumRotations(heightMeters));
  }

  private static double toDrumRotations(double meters) {
    return meters / ElevatorConstants.METERS_PER_DRUM_ROTATION;
  }

  private static double toMeters(double drumRotations) {
    return drumRotations * ElevatorConstants.METERS_PER_DRUM_ROTATION;
  }
}
