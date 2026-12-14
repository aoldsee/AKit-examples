package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Pushing the stick away from the driver should drive away from the driver on either alliance. Blue
 * drivers stand at the low-x end of the field and red drivers at the high-x end, so "away" is +x on
 * blue and -x on red.
 */
class DriverFrameTest {
  /** Field-frame velocity for a full stick push away from the driver. */
  private static ChassisVelocities fieldVelocityForStickForward(
      Rotation2d robotHeading, boolean onRed) {
    var driverHeading = DriveCommands.driverRelativeHeading(robotHeading, onRed);
    // What the drive commands do: treat stick input as field-relative in the driver's frame.
    var robotRelative = new ChassisVelocities(1.0, 0.0, 0.0).toRobotRelative(driverHeading);
    return robotRelative.toFieldRelative(robotHeading);
  }

  @Test
  void blueStickForwardDrivesTowardPositiveX() {
    var field = fieldVelocityForStickForward(Rotation2d.ZERO, false);
    assertEquals(1.0, field.vx, 1e-9);
    assertEquals(0.0, field.vy, 1e-9);
  }

  @Test
  void redStickForwardDrivesTowardNegativeX() {
    var field = fieldVelocityForStickForward(Rotation2d.ZERO, true);
    assertEquals(-1.0, field.vx, 1e-9);
    assertEquals(0.0, field.vy, 1e-9);
  }

  @Test
  void directionDoesNotDependOnWhichWayTheRobotFaces() {
    for (double degrees = -180; degrees < 180; degrees += 30) {
      var heading = Rotation2d.fromDegrees(degrees);
      assertEquals(1.0, fieldVelocityForStickForward(heading, false).vx, 1e-9, "blue " + degrees);
      assertEquals(-1.0, fieldVelocityForStickForward(heading, true).vx, 1e-9, "red " + degrees);
    }
  }
}
