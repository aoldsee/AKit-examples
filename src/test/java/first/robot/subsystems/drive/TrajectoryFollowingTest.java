package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisAccelerations;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.trajectory.HolonomicSample;

/** The trajectory follower's math: the sample's velocity, plus a pull back toward the path. */
class TrajectoryFollowingTest {
  private static HolonomicSample sampleAt(Pose2d pose, ChassisVelocities velocity) {
    return new HolonomicSample(0.0, pose, velocity, new ChassisAccelerations());
  }

  @Test
  void onThePathItDrivesAtTheSamplesVelocity() {
    var pose = new Pose2d(2.0, 3.0, Rotation2d.fromDegrees(30));
    var velocity = new ChassisVelocities(1.5, -0.5, 0.8);
    var output = DriveCommands.trajectoryVelocity(pose, sampleAt(pose, velocity));
    assertEquals(1.5, output.vx, 1e-9);
    assertEquals(-0.5, output.vy, 1e-9);
    assertEquals(0.8, output.omega, 1e-9);
  }

  @Test
  void behindThePathItSpeedsUpTowardIt() {
    var target = new Pose2d(2.0, 3.0, Rotation2d.ZERO);
    var behind = new Pose2d(1.9, 3.0, Rotation2d.ZERO);
    var output =
        DriveCommands.trajectoryVelocity(
            behind, sampleAt(target, new ChassisVelocities(1.0, 0, 0)));
    assertEquals(1.5, output.vx, 1e-9, "1 m/s planned, plus 5 x 0.1 m of catching up");
    assertEquals(0.0, output.vy, 1e-9);
  }

  @Test
  void headingErrorTakesTheShortWayAround() {
    // 179 degrees against -179 is 2 degrees off, so the correction is small and clockwise.
    var target = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(179));
    var pose = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-179));
    var output = DriveCommands.trajectoryVelocity(pose, sampleAt(target, new ChassisVelocities()));
    assertEquals(5.0 * Math.toRadians(-2.0), output.omega, 1e-9);
  }
}
