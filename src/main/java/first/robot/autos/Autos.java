package first.robot.autos;

import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCommands;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.intake.Intake;
import org.wpilib.command3.Command;
import org.wpilib.math.kinematics.ChassisVelocities;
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
 * <p>PathPlanner autos would go here too, once PathPlannerLib supports Commands v3. Its AutoBuilder
 * builds v2 commands, and the v2 and v3 vendordeps can't be installed together.
 */
public final class Autos {
  private Autos() {}

  // Forward speed, sideways speed (m/s), and turning speed (rad/s), in the robot's own frame.
  private static final ChassisVelocities FORWARD_1_MPS = new ChassisVelocities(1.0, 0.0, 0.0);

  // Alignment only finishes once the robot is within a couple of centimeters and nearly stopped,
  // and noisy vision on a real field can keep it from ever getting there. After this long the
  // routine moves on from wherever the robot ended up instead of using up the rest of auto.
  private static final Time ALIGN_TIMEOUT = Units.Seconds.of(3.0);

  /** Sits still. The safe default. */
  public static Command none(Drive drive) {
    return drive.run(coroutine -> drive.stop()).named("Auto.None");
  }

  public static Command driveForward(Drive drive) {
    return DriveCommands.driveFor(drive, FORWARD_1_MPS, 2.0);
  }

  /** Sequencing one mechanism: each step finishes before the next starts. */
  public static Command elevatorUpPauseStow(Elevator elevator) {
    return Command.noRequirements(
            coroutine -> {
              coroutine.await(elevator.goTo(ElevatorConstants.HIGH_METERS));
              coroutine.wait(Units.Seconds.of(1.0));
              coroutine.await(elevator.goTo(ElevatorConstants.STOWED_METERS));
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
              coroutine.await(elevator.goTo(ElevatorConstants.STOWED_METERS));
            })
        .named("Auto.ScorePreload");
  }
}
