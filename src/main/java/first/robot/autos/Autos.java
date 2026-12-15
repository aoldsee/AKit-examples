package first.robot.autos;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCommands;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.intake.Intake;
import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectory;
import org.wpilib.math.trajectory.DrivetrainSplineTrajectoryGenerator;
import org.wpilib.math.trajectory.TrajectoryConfig;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Time;

/**
 * Autonomous routines built from the mechanisms' own commands.
 *
 * <p>A command that uses one mechanism lives with that mechanism (Elevator.goTo, DriveCommands,
 * Intake.eject). Routines that combine several don't belong to any one of them, so they live here.
 * RobotContainer puts them in the auto chooser.
 *
 * <p>Each routine is a coroutine that reads top to bottom: {@code await} runs a command and waits
 * for it to finish, and {@code awaitAll} runs several at once and waits for all of them. Running
 * two commands at once only works when they need different mechanisms.
 *
 * <p>Paths from a path planner would go here too, through DriveCommands.followTrajectory once their
 * samples are converted to WPILib's HolonomicSample. followSCurve shows the same thing with a path
 * WPILib generates.
 */
public final class Autos {
  private Autos() {}

  // Forward speed, sideways speed (m/s), and turning speed (rad/s), in the robot's own frame.
  private static final ChassisVelocities FORWARD_1_MPS = new ChassisVelocities(1.0, 0.0, 0.0);

  // Alignment only finishes once the robot is within a couple of centimeters and nearly stopped,
  // and noisy vision on a real field can keep it from ever getting there. After this long the
  // routine moves on from wherever the robot ended up instead of using up the rest of auto.
  private static final Time ALIGN_TIMEOUT = Units.Seconds.of(3.0);

  // The S-curve's speed limits, well under the drive's top speed so there's headroom for the
  // follower's corrections. m/s and m/s^2.
  private static final double S_CURVE_MAX_VELOCITY = 2.5;
  private static final double S_CURVE_MAX_ACCEL = 3.0;

  /** Sits still. The safe default. */
  public static Command none(Drive drive) {
    return drive.run(coroutine -> drive.stop()).named("Auto.None");
  }

  public static Command driveForward(Drive drive) {
    return DriveCommands.driveFor(drive, FORWARD_1_MPS, 2.0);
  }

  /**
   * Follows an S-curve that starts wherever the robot is: 3 m forward and 1 m to the left, ending
   * facing the way it started. Starting from the robot's own pose means it works from any spot and
   * on either alliance, with nothing to flip.
   */
  public static Command followSCurve(Drive drive) {
    return DriveCommands.followTrajectory(drive, () -> sCurveFrom(drive.getPose()));
  }

  /**
   * WPILib's spline generator fits a smooth curve through the start and end poses, then works out
   * when the robot reaches each point without going over the speed and acceleration limits. The
   * robot faces along the curve the whole way, so it turns as the path bends. Public for the drive
   * sim test.
   */
  public static DrivetrainSplineTrajectory sCurveFrom(Pose2d start) {
    var end = start.transformBy(new Transform2d(3.0, 1.0, Rotation2d.ZERO));
    return DrivetrainSplineTrajectoryGenerator.generate(
        start, List.of(), end, new TrajectoryConfig(S_CURVE_MAX_VELOCITY, S_CURVE_MAX_ACCEL));
  }

  /** Sequencing one mechanism: each step finishes before the next starts. */
  public static Command elevatorUpPauseStow(Elevator elevator) {
    return Command.noRequirements(
            coroutine -> {
              coroutine.await(elevator.goTo(ElevatorConstants.HIGH_METERS));
              coroutine.wait(Units.Seconds.of(1.0));
              coroutine.await(elevator.stow());
            })
        .named("Auto.ElevatorUpPauseStow");
  }

  /** Two mechanisms at once, finishing when both have. */
  public static Command driveForwardWhileRaisingElevator(Drive drive, Elevator elevator) {
    return Command.noRequirements(
            coroutine ->
                coroutine.awaitAll(
                    DriveCommands.driveFor(drive, FORWARD_1_MPS, 2.0),
                    elevator.goTo(ElevatorConstants.MID_METERS)))
        .named("Auto.DriveForwardWhileRaisingElevator");
  }

  /** Drive into position and raise the elevator together, then wait until both have arrived. */
  public static Command alignWhileRaisingElevator(Drive drive, Elevator elevator) {
    return Command.noRequirements(
            coroutine ->
                coroutine.awaitAll(
                    DriveCommands.alignToNearestTag(drive).withTimeout(ALIGN_TIMEOUT),
                    elevator.goTo(ElevatorConstants.MID_METERS)))
        .named("Auto.AlignWhileRaisingElevator");
  }

  /** A full scoring routine: line up with the elevator raised, eject the preload, then stow. */
  public static Command scorePreload(Drive drive, Elevator elevator, Intake intake) {
    return Command.noRequirements(
            coroutine -> {
              coroutine.awaitAll(
                  DriveCommands.alignToNearestTag(drive).withTimeout(ALIGN_TIMEOUT),
                  elevator.goTo(ElevatorConstants.MID_METERS));
              coroutine.await(intake.eject());
              coroutine.await(elevator.stow());
            })
        .named("Auto.ScorePreload");
  }
}
