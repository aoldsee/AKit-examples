package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.Arrays;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Drive's odometry merge with fake IO: the test hands Drive exactly the high-rate samples it wants,
 * including the awkward cases a real CAN bus produces (a dropped frame, a gyro that drops out).
 */
class DriveOdometryTest {
  private static final double SAMPLE_PERIOD = 0.004;
  private static double nextTimestamp = 0.0;

  /** Hands over whatever samples the test queued, once, like the odometry thread's queues. */
  private static class FakeModuleIO implements ModuleIO {
    double drivePositionRad = 0.0;
    Rotation2d angle = Rotation2d.ZERO;
    double[] timestamps = {};
    double[] positions = {};
    Rotation2d[] angles = {};

    @Override
    public void updateInputs(ModuleIOInputs inputs) {
      inputs.driveConnected = true;
      inputs.turnConnected = true;
      inputs.turnEncoderConnected = true;
      inputs.drivePositionRad = drivePositionRad;
      inputs.turnPosition = angle;
      inputs.turnAbsolutePosition = angle;
      inputs.odometryTimestamps = timestamps;
      inputs.odometryDrivePositionsRad = positions;
      inputs.odometryTurnPositions = angles;
      timestamps = new double[] {};
      positions = new double[] {};
      angles = new Rotation2d[] {};
    }

    /** Drops the newest queued sample, as if its CAN frame never arrived. */
    void dropLastSample() {
      timestamps = Arrays.copyOf(timestamps, timestamps.length - 1);
      positions = Arrays.copyOf(positions, positions.length - 1);
      angles = Arrays.copyOf(angles, angles.length - 1);
    }
  }

  private static class FakeGyroIO implements GyroIO {
    boolean connected = true;
    Rotation2d yaw = Rotation2d.ZERO;
    double[] timestamps = {};
    Rotation2d[] yaws = {};

    @Override
    public void updateInputs(GyroIOInputs inputs) {
      inputs.connected = connected;
      inputs.yawPosition = yaw;
      inputs.odometryYawTimestamps = timestamps;
      inputs.odometryYawPositions = yaws;
      timestamps = new double[] {};
      yaws = new Rotation2d[] {};
    }
  }

  private static final FakeModuleIO[] modules = new FakeModuleIO[4];
  private static final FakeGyroIO gyro = new FakeGyroIO();
  // One Drive for the whole class: its alerts are registered by name and can't be created twice.
  private static Drive drive;

  @BeforeAll
  static void setup() {
    HAL.initialize();
    for (int i = 0; i < modules.length; i++) {
      modules[i] = new FakeModuleIO();
    }
    drive = new Drive(gyro, modules[0], modules[1], modules[2], modules[3]);
  }

  /**
   * One still sample with the gyro back at zero and the wheels straight, so nothing the last test
   * left behind (a wheel-integrated heading, turned wheels) carries into this one.
   */
  @BeforeEach
  void zero() {
    gyro.connected = true;
    gyro.yaw = Rotation2d.ZERO;
    queueSamples(1, allWheels(Rotation2d.ZERO), 0.0, 0.0);
    drive.periodic();
    drive.setPose(Pose2d.ZERO);
  }

  /**
   * Queues {@code count} samples on every module and the gyro. Each wheel points at its entry in
   * {@code wheelAngles} and turns {@code radPerSample} further each sample; the gyro reports {@code
   * yawPerSample} more each sample.
   */
  private static void queueSamples(
      int count, Rotation2d[] wheelAngles, double radPerSample, double yawPerSample) {
    double[] timestamps = new double[count];
    for (int s = 0; s < count; s++) {
      nextTimestamp += SAMPLE_PERIOD;
      timestamps[s] = nextTimestamp;
    }
    for (int m = 0; m < modules.length; m++) {
      var module = modules[m];
      module.timestamps = timestamps;
      module.positions = new double[count];
      module.angles = new Rotation2d[count];
      for (int s = 0; s < count; s++) {
        module.drivePositionRad += radPerSample;
        module.positions[s] = module.drivePositionRad;
        module.angles[s] = wheelAngles[m];
      }
      module.angle = wheelAngles[m];
    }
    gyro.timestamps = timestamps;
    gyro.yaws = new Rotation2d[count];
    for (int s = 0; s < count; s++) {
      gyro.yaw = gyro.yaw.plus(new Rotation2d(yawPerSample));
      gyro.yaws[s] = gyro.yaw;
    }
  }

  private static Rotation2d[] allWheels(Rotation2d angle) {
    return new Rotation2d[] {angle, angle, angle, angle};
  }

  @Test
  void aDroppedSampleIsSkippedAndCaughtUpNextLoop() {
    queueSamples(3, allWheels(Rotation2d.ZERO), 1.0, 0.0);
    modules[2].dropLastSample();
    drive.periodic();
    // Only the two samples every module has were used.
    assertEquals(2 * DriveConstants.WHEEL_RADIUS_METERS, drive.getPose().getX(), 1e-6);

    // Positions are totals, so the next sample lands where it should despite the gap.
    queueSamples(1, allWheels(Rotation2d.ZERO), 1.0, 0.0);
    drive.periodic();
    assertEquals(4 * DriveConstants.WHEEL_RADIUS_METERS, drive.getPose().getX(), 1e-6);
    assertEquals(0.0, drive.getPose().getY(), 1e-6);
  }

  @Test
  void disconnectedGyroFallsBackToWheelHeading() {
    gyro.connected = false;
    // Wheels tangent to the circle through the modules, so driving them spins the robot in place
    // (counterclockwise for positive wheel motion).
    var spinAngles = new Rotation2d[4];
    for (int m = 0; m < 4; m++) {
      spinAngles[m] =
          DriveConstants.MODULE_TRANSLATIONS[m]
              .getAngle()
              .orElseThrow()
              .plus(Rotation2d.fromDegrees(90));
    }
    double radPerSample = 0.1;
    int samples = 10;
    queueSamples(samples, spinAngles, radPerSample, 0.0);
    drive.periodic();

    // Each wheel travels an arc of the robot's turn at the drive base radius.
    double arcMeters = samples * radPerSample * DriveConstants.WHEEL_RADIUS_METERS;
    double expectedHeading = arcMeters / DriveConstants.DRIVE_BASE_RADIUS;
    assertEquals(expectedHeading, drive.getRotation().getRadians(), 1e-6);
    assertEquals(0.0, drive.getPose().getTranslation().getNorm(), 1e-6, "spun in place");
  }
}
