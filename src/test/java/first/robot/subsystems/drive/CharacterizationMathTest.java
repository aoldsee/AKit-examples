package first.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;

/**
 * The math behind the characterization routines, on made-up data with a known answer. The sim tests
 * in DriveSimTest check the same routines end to end, but take 12 s each.
 */
class CharacterizationMathTest {
  @Test
  void feedforwardFitRecoversAnExactLine() {
    List<Double> velocities = new ArrayList<>();
    List<Double> voltages = new ArrayList<>();
    for (double v = 0.1; v < 3.0; v += 0.1) {
      velocities.add(v);
      voltages.add(0.25 + 0.75 * v);
    }
    var fit = DriveCharacterization.fitFeedforward(velocities, voltages);
    assertEquals(0.25, fit.kS(), 1e-9);
    assertEquals(0.75, fit.kV(), 1e-9);
  }

  @Test
  void feedforwardFitAveragesOutNoise() {
    // Alternating +/-0.05 V on every sample cancels out, so the fit lands on the true line.
    List<Double> velocities = new ArrayList<>();
    List<Double> voltages = new ArrayList<>();
    double sign = 1.0;
    for (double v = 0.1; v < 3.0; v += 0.05) {
      velocities.add(v);
      velocities.add(v);
      voltages.add(0.2 + 0.7 * v + 0.05 * sign);
      voltages.add(0.2 + 0.7 * v - 0.05 * sign);
      sign = -sign;
    }
    var fit = DriveCharacterization.fitFeedforward(velocities, voltages);
    assertEquals(0.2, fit.kS(), 1e-9);
    assertEquals(0.7, fit.kV(), 1e-9);
  }

  @Test
  void wheelRadiusFromOneFullTurn() {
    // A full turn moves each wheel 2 pi * base radius meters. With a 5 cm wheel that's
    // (2 pi * base radius / 0.05) radians of wheel rotation.
    double wheelRadius = 0.05;
    double gyroDelta = 2 * Math.PI;
    double wheelRotation = gyroDelta * DriveConstants.DRIVE_BASE_RADIUS / wheelRadius;
    double[] start = {1.0, -2.0, 3.0, 0.0};
    // Wheels on the two sides spin opposite ways when the robot turns in place; the math uses
    // each wheel's distance, not its direction.
    double[] end = {
      start[0] + wheelRotation,
      start[1] - wheelRotation,
      start[2] + wheelRotation,
      start[3] - wheelRotation
    };
    var result = DriveCharacterization.wheelRadius(start, end, gyroDelta);
    assertEquals(wheelRadius, result.radiusMeters(), 1e-9);
    assertEquals(wheelRotation, result.wheelDeltaRad(), 1e-9);
  }
}
