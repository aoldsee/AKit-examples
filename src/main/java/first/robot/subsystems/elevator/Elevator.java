package first.robot.subsystems.elevator;

import first.robot.util.MotorFaults;
import first.robot.util.TunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.mechanism.LoggedMechanism2d;
import org.littletonrobotics.junction.mechanism.LoggedMechanismLigament2d;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Mechanism;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.util.MathUtil;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.util.Color8Bit;

/**
 * An elevator that moves its carriage between heights and holds them against gravity.
 *
 * <p>Commands own the motor output: {@link #goTo} moves to a goal and finishes on arrival, and
 * {@link #hold} (the default command, set in Controls) keeps commanding the last goal. Like {@link
 * first.robot.subsystems.drive.Drive}, the robot must call {@link #periodic()} every loop before
 * running the scheduler.
 *
 * <p>{@code run(...)} and {@code runRepeatedly(...)}, used below to build commands, come from the
 * {@link Mechanism} interface.
 *
 * <p>The elevator's PID doesn't run here. This class decides the goal height; {@code io.setHeight}
 * hands it to the motor controller, which runs the control loop itself, a thousand times a second.
 * See ElevatorIOTalonFX for its setup and gains.
 *
 * <p>Heights are in meters. The elevator has three kinds of limit: hard stops are the physical
 * metal the carriage rests against, limit switches close just before them and block any further
 * push toward the stop, and soft limits are a little further inside, where the code stops so the
 * switches are only a backup.
 *
 * <p><b>Homing.</b> The motors count rotations from wherever they were at power-on, so the height
 * is only known once it has been set from the drum encoder. That happens whenever the carriage
 * comes to rest on the bottom limit switch: it's then within the drum's first turn, so the
 * encoder's reading pins down the height exactly. A robot that powers on with the carriage resting
 * at the bottom is homed before it ever enables, and every {@link #stow} homes it again. Until it's
 * homed, {@link #hold} leaves the motors off and {@link #goTo} drives down to the switch before
 * going anywhere.
 */
public class Elevator implements Mechanism {
  private final ElevatorIO io;
  // Generated at build time from ElevatorIO.ElevatorIOInputs (see @AutoLog there), so it isn't
  // in src/.
  private final ElevatorIOInputsAutoLogged inputs = new ElevatorIOInputsAutoLogged();
  private final Alert leaderDisconnectedAlert =
      new Alert(
          "Elevator", "LeaderDisconnected", "Disconnected elevator leader motor.", Level.HIGH);
  private final Alert followerDisconnectedAlert =
      new Alert(
          "Elevator", "FollowerDisconnected", "Disconnected elevator follower motor.", Level.HIGH);
  private final Alert encoderDisconnectedAlert =
      new Alert(
          "Elevator",
          "EncoderDisconnected",
          "Disconnected elevator drum encoder: the elevator can't home.",
          Level.HIGH);
  private final Alert candiDisconnectedAlert =
      new Alert(
          "Elevator",
          "CANdiDisconnected",
          "Disconnected elevator CANdi: the limit switches can't stop the elevator.",
          Level.HIGH);
  private final Alert notHomedAlert =
      new Alert(
          "Elevator",
          "NotHomed",
          "Elevator not homed: it will drive down to the bottom switch before its first move.",
          Level.MEDIUM);
  private final Alert homingFailedAlert =
      new Alert(
          "Elevator",
          "HomingFailed",
          "Elevator didn't home in time. Check the bottom switch, its wiring, and the drum encoder.",
          Level.HIGH);
  private final MotorFaults.Alerts leaderFaultAlerts = new MotorFaults.Alerts("Elevator", "Leader");
  private final MotorFaults.Alerts followerFaultAlerts =
      new MotorFaults.Alerts("Elevator", "Follower");

  private boolean homed = false;
  // Whether it has homed since the bottom switch last closed, so resting on the switch homes once
  // rather than every loop.
  private boolean homedOnThisPress = false;

  // NaN ("not a number") until set while disabled and homed (see periodic), so hold() commands
  // nothing before then.
  private double goalMeters = Double.NaN;

  // Drawing for AdvantageScope's Mechanism tab: the measured carriage and the goal side by side,
  // as vertical bars growing from the bottom of travel.
  private final LoggedMechanism2d mechanism2d =
      new LoggedMechanism2d(0.6, ElevatorConstants.MAX_HEIGHT_METERS + 0.2);
  private final LoggedMechanismLigament2d measuredLigament =
      mechanism2d
          .getRoot("Measured", 0.2, 0.1)
          .append(
              new LoggedMechanismLigament2d("Measured", 0.0, 90.0, 8, new Color8Bit(255, 165, 0)));
  private final LoggedMechanismLigament2d goalLigament =
      mechanism2d
          .getRoot("Goal", 0.4, 0.1)
          .append(new LoggedMechanismLigament2d("Goal", 0.0, 90.0, 3, new Color8Bit(0, 200, 255)));

  // Editable from the dashboard under /Tuning/Elevator/ in tuning mode.
  private final TunableNumber kP = new TunableNumber("Elevator/kP", ElevatorConstants.GAINS.kP());
  private final TunableNumber kD = new TunableNumber("Elevator/kD", ElevatorConstants.GAINS.kD());
  private final TunableNumber kG = new TunableNumber("Elevator/kG", ElevatorConstants.GAINS.kG());
  private final TunableNumber cruiseVelocity =
      new TunableNumber("Elevator/CruiseVelocity", ElevatorConstants.GAINS.cruiseVelocity());
  private final TunableNumber acceleration =
      new TunableNumber("Elevator/Acceleration", ElevatorConstants.GAINS.acceleration());
  // What the motor controller currently has, so gains are only re-sent when one changes.
  private ElevatorIO.Gains appliedGains = ElevatorConstants.GAINS;

  public Elevator(ElevatorIO io) {
    this.io = io;
  }

  public void periodic() {
    io.updateInputs(inputs);
    Logger.processInputs("Elevator", inputs);

    var gains =
        new ElevatorIO.Gains(
            kP.get(), kD.get(), kG.get(), cruiseVelocity.get(), acceleration.get());
    if (!gains.equals(appliedGains)) {
      io.setGains(gains);
      appliedGains = gains;
    }

    // A rebooted Talon counts from zero again. Forgetting the height makes goTo and stow find
    // the switch before trusting it.
    if (inputs.leaderRebooted) {
      homed = false;
    }

    // Each time the carriage comes to rest on the bottom switch it homes again, so counts the
    // motors lost since (a skipped gear tooth, say) are corrected at the next stow. Waiting until
    // it has stopped keeps the encoder reading's age from mattering, and a disconnected encoder's
    // last reading could be anything, so it can't home the elevator.
    if (!inputs.bottomLimitPressed) {
      homedOnThisPress = false;
    } else if ((!homed || !homedOnThisPress)
        && inputs.encoderConnected
        && Math.abs(inputs.velocityMetersPerSec)
            < ElevatorConstants.HOMING_STOPPED_METERS_PER_SEC) {
      double height = heightFromDrumEncoder(inputs.drumRotations);
      io.resetHeight(height);
      // The Talon only reports the new height from its next status frame. Use it now, so nothing
      // this loop (the goal, a homing command finishing) acts on the old count.
      inputs.heightMeters = height;
      homed = true;
      homedOnThisPress = true;
      homingFailedAlert.set(false);
    }

    // While disabled the carriage can be moved by hand or drift down. Following it means enabling
    // holds where it is now instead of jumping to an old goal. Robot code always starts disabled,
    // so this also sets the first goal.
    if (RobotState.isDisabled()) {
      goalMeters = homed ? inputs.heightMeters : Double.NaN;
    }

    measuredLigament.setLength(homed ? inputs.heightMeters : 0.0);
    goalLigament.setLength(Double.isNaN(goalMeters) ? 0.0 : goalMeters);
    Logger.recordOutput("Elevator/Mechanism2d", mechanism2d);

    leaderDisconnectedAlert.set(!inputs.leaderConnected);
    followerDisconnectedAlert.set(!inputs.followerConnected);
    encoderDisconnectedAlert.set(!inputs.encoderConnected);
    candiDisconnectedAlert.set(!inputs.candiConnected);
    notHomedAlert.set(!homed);
    leaderFaultAlerts.update(inputs.leaderFaults);
    followerFaultAlerts.update(inputs.followerFaults);
  }

  /**
   * Height from the drum encoder, valid only while the carriage is within the drum's first turn.
   * Wrapped to [-0.5, 0.5) turns, so a carriage resting at the bottom with the offset a hair off
   * reads just below 0 instead of nearly a full turn up. Package-private for the unit tests.
   */
  static double heightFromDrumEncoder(double drumRotations) {
    return MathUtil.inputModulus(drumRotations, -0.5, 0.5)
        * ElevatorConstants.METERS_PER_DRUM_ROTATION;
  }

  /**
   * Moves to {@code heightMeters} and finishes once there, homing first if needed. The carriage
   * keeps holding the height afterward through the default {@link #hold} command.
   */
  public Command goTo(double heightMeters) {
    // Never past the soft limits. Clamped here, before the name is built, so the name shows where
    // the carriage will really go.
    double clamped =
        Math.clamp(
            heightMeters,
            ElevatorConstants.SOFT_MIN_HEIGHT_METERS,
            ElevatorConstants.SOFT_MAX_HEIGHT_METERS);
    return run(coroutine -> {
          goalMeters = clamped;
          while (!isAtGoal()) {
            // Never homed, or the height was lost on the way (see periodic): find it first.
            if (!homed && !driveDownUntilHomed(coroutine)) {
              return;
            }
            io.setHeight(goalMeters);
            coroutine.yield();
          }
        })
        .named("Elevator.GoTo[" + Math.round(clamped * 100) + " cm]");
  }

  /**
   * Lowers the carriage onto the bottom stop and leaves it resting there, motors off. Finishes once
   * it's down, or gives up after {@link ElevatorConstants#HOMING_TIMEOUT_SECONDS} of searching.
   * Landing on the bottom switch homes the elevator each time (see periodic), so it's also the way
   * to fix a height that looks wrong.
   */
  public Command stow() {
    return run(coroutine -> {
          // Quickly down to the soft limit if the height is known, then gently onto the switch.
          goalMeters = ElevatorConstants.SOFT_MIN_HEIGHT_METERS;
          while (homed && !isAtGoal()) {
            io.setHeight(goalMeters);
            coroutine.yield();
          }
          if (driveDownUntilHomed(coroutine)) {
            // Below the soft limit, so hold() leaves it resting.
            goalMeters = inputs.heightMeters;
          }
        })
        .named("Elevator.Stow");
  }

  /**
   * @return whether it homed before timing out
   */
  private boolean driveDownUntilHomed(Coroutine coroutine) {
    // Forget the old homing so this run must see the switch again.
    homed = false;
    var timer = Timer.createStarted();
    while (!homed) {
      if (timer.hasElapsed(ElevatorConstants.HOMING_TIMEOUT_SECONDS)) {
        io.setVoltage(0.0);
        homingFailedAlert.set(true);
        return false;
      }
      // The leader's reverse limit cuts this once the switch closes, and the carriage stops.
      io.setVoltage(ElevatorConstants.HOMING_VOLTS);
      coroutine.yield();
    }
    return true;
  }

  /** Keeps commanding the current goal. Never finishes; meant as the default command. */
  public Command hold() {
    return runRepeatedly(
            () -> {
              if (!homed || Double.isNaN(goalMeters)) {
                // Height unknown, so there's no goal to hold. Motors off until goTo or stow
                // finds the bottom switch.
                io.setVoltage(0.0);
              } else if (goalMeters < ElevatorConstants.SOFT_MIN_HEIGHT_METERS) {
                // Stowed, or resting on the bottom stop when the robot enabled. Commanding that
                // height would get it clamped to the soft limit, lifting the carriage. Leave it
                // resting instead.
                io.setVoltage(0.0);
              } else {
                io.setHeight(goalMeters);
              }
            })
        .named("Elevator.Hold");
  }

  @AutoLogOutput(key = "Elevator/GoalMeters")
  public double getGoalMeters() {
    return goalMeters;
  }

  public double getHeightMeters() {
    return inputs.heightMeters;
  }

  @AutoLogOutput(key = "Elevator/Homed")
  public boolean isHomed() {
    return homed;
  }

  /**
   * High enough that hard driving could tip the robot, so the drive goes easier (see Controls). An
   * elevator that isn't homed counts as raised, since its height is unknown.
   */
  @AutoLogOutput(key = "Elevator/Raised")
  public boolean isRaised() {
    return !homed || inputs.heightMeters > ElevatorConstants.RAISED_HEIGHT_METERS;
  }

  @AutoLogOutput(key = "Elevator/AtGoal")
  public boolean isAtGoal() {
    return homed
        && Math.abs(inputs.heightMeters - goalMeters) < ElevatorConstants.AT_GOAL_TOLERANCE_METERS;
  }
}
