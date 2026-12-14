package first.robot;

import first.robot.field.FieldGeometry;
import first.robot.subsystems.drive.Drive;
import first.robot.subsystems.drive.DriveCommands;
import first.robot.subsystems.drive.DriveConstants;
import first.robot.subsystems.elevator.Elevator;
import first.robot.subsystems.elevator.ElevatorConstants;
import first.robot.subsystems.intake.Intake;
import java.util.function.DoubleSupplier;
import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.driverstation.RobotState;
import org.wpilib.units.Units;

/** Every gamepad button and stick, and what it does. */
public final class Controls {
  private Controls() {}

  /**
   * Connects the driver's gamepad to commands. Bindings use CommandGamepad's positional names, so
   * they work with any gamepad the Driver Station recognizes. The DS maps every controller onto the
   * same layout:
   *
   * <pre>
   * CommandGamepad   Xbox      DualSense
   * faceDown         A         Cross
   * faceRight        B         Circle
   * faceLeft         X         Square
   * faceUp           Y         Triangle
   * left/rightBumper LB/RB     L1/R1
   * left/rightTrigger LT/RT    L2/R2
   * back / start     View/Menu Create/Options
   * </pre>
   *
   * CommandXboxController and CommandDualSenseController read these same buttons under brand names.
   * They add no buttons CommandGamepad lacks (it has the touchpad and misc buttons too), so
   * choosing one is only about which names read better.
   */
  public static void bind(Drive drive, Elevator elevator, Intake intake) {
    var driver = new CommandGamepad(0);

    // Every button below goes through teleop(), and the sticks read zero outside teleop. Otherwise
    // the driver could steer during autonomous: an auto that leaves the drive idle (or finishes
    // early) hands it to the joystick default command, and a button press would cancel the auto's
    // own commands.
    //
    // +x on the field is away from the driver and +y is to the left. A stick's up-down axis is its
    // y, so the left stick's y feeds the field's x, and its x feeds the field's y. Pushed forward
    // and pushed left both read negative, so both get flipped. This flip is only about the stick;
    // flipping for the red alliance is a separate step, in DriveCommands.driverRelativeHeading.
    DoubleSupplier forward = teleopOnly(() -> -driver.getLeftY());
    DoubleSupplier left = teleopOnly(() -> -driver.getLeftX());
    DoubleSupplier turn = teleopOnly(() -> -driver.getRightX());

    // Intake and elevator: hold a trigger to run the rollers, tap the D-pad to move the elevator.
    // Each mechanism's default command runs whenever no button is using it.
    intake.setDefaultCommand(intake.hold());
    teleop(driver.leftTrigger()).whileTrue(intake.intake());
    teleop(driver.rightTrigger()).whileTrue(intake.eject());

    elevator.setDefaultCommand(elevator.hold());
    teleop(driver.dpadUp()).onTrue(elevator.goTo(ElevatorConstants.HIGH_METERS));
    teleop(driver.dpadRight()).onTrue(elevator.goTo(ElevatorConstants.MID_METERS));
    teleop(driver.dpadDown()).onTrue(elevator.goTo(ElevatorConstants.STOWED_METERS));
    // Re-finds the bottom, for when the height looks wrong (a slipped cable, say).
    teleop(driver.back()).onTrue(elevator.home());

    // The elevator limits the driving. A raised carriage puts the robot's center of gravity high,
    // where a hard start or stop could tip it. So: lowered, no extra limit (infinity); raised, a
    // gentler acceleration. It's a supplier (a function), not a plain number, so the drive
    // commands call it every loop and see the elevator's current state. The stick inputs above
    // are suppliers for the same reason.
    DoubleSupplier driveAccelCap =
        () ->
            elevator.isRaised()
                ? DriveConstants.ELEVATOR_RAISED_MAX_ACCEL
                : Double.POSITIVE_INFINITY;

    drive.setDefaultCommand(DriveCommands.joystickDrive(drive, forward, left, turn, driveAccelCap));

    // Lock the wheels in an X until the driver moves a stick, then joystick driving takes over.
    teleop(driver.faceLeft()).onTrue(DriveCommands.xLock(drive, forward, left, turn));

    // Hold to drive robot-relative: stick forward is the robot's own forward instead of away from
    // the driver. Try spinning the robot to face the driver, then driving with and without it.
    teleop(driver.faceRight())
        .whileTrue(DriveCommands.robotRelativeDrive(drive, forward, left, turn, driveAccelCap));

    // Hold faceDown (A on Xbox) to keep the robot facing downfield while still driving with the
    // left stick.
    teleop(driver.faceDown())
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive, forward, left, FieldGeometry::downfield, driveAccelCap));

    // Hold to keep facing our hub while still driving, for aiming on the move. The heading is
    // worked out fresh every loop, so it tracks as the robot moves.
    teleop(driver.leftBumper())
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                forward,
                left,
                () ->
                    FieldGeometry.headingToward(
                        drive.getPose(), FieldGeometry.flipIfRed(FieldGeometry.BLUE_HUB_CENTER)),
                driveAccelCap));

    // Hold to line up in front of the nearest AprilTag, then buzz the controller on arrival so the
    // driver doesn't have to look at a dashboard. A small routine: wait for the alignment to
    // finish (it only finishes once lined up with the tag it picked), then rumble. Letting go
    // cancels it, and the sticks take over again.
    teleop(driver.rightBumper())
        .whileTrue(
            Command.noRequirements(
                    coroutine -> {
                      coroutine.await(DriveCommands.alignToNearestTag(drive));
                      coroutine.await(rumble(driver, 0.3));
                    })
                .named("Driver.AlignAndRumble"));
  }

  private static Trigger teleop(Trigger button) {
    return button.and(RobotModeTriggers.teleop());
  }

  private static DoubleSupplier teleopOnly(DoubleSupplier stick) {
    return () -> RobotState.isTeleopEnabled() ? stick.getAsDouble() : 0.0;
  }

  /** Rumbles both sides of the driver's controller for a moment. */
  private static Command rumble(CommandGamepad driver, double seconds) {
    return Command.noRequirements(
            coroutine -> {
              setRumble(driver, 1.0);
              coroutine.wait(Units.Seconds.of(seconds));
              setRumble(driver, 0.0);
            })
        // Without this, canceling mid-rumble would leave the controller buzzing.
        .whenExited(() -> setRumble(driver, 0.0))
        .named("Driver.Rumble");
  }

  private static void setRumble(CommandGamepad driver, double strength) {
    driver.getHID().setRumble(RumbleType.LEFT_RUMBLE, strength);
    driver.getHID().setRumble(RumbleType.RIGHT_RUMBLE, strength);
  }
}
