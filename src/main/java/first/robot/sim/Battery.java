package first.robot.sim;

/**
 * A simple model of the robot's battery: an ideal voltage source behind a resistor. Every amp the
 * robot draws drops the voltage the electronics see by (amps * resistance). That's the whole story
 * behind most brownouts: draw enough current at once and the voltage falls below what the
 * controller needs to stay running.
 */
public final class Battery {
  // Resting voltage of a lead-acid battery at full and empty charge, roughly linear in between.
  // Measured with no load; under load, subtract current times resistance.
  public static final double FULL_VOLTS = 12.8;
  public static final double EMPTY_VOLTS = 11.8;

  /**
   * The battery's own resistance, in ohms. The MK ES17-12 datasheet lists about 12 milliohms, but
   * measures it at 1 kHz, which leaves out some of the slower sag under a steady load, so a real
   * one under load reads a little higher. A worn battery reads higher still.
   *
   * <p>The same datasheet rates the battery for only 270 A for 5 seconds.
   */
  public static final double BATTERY_RESISTANCE_OHMS = 0.012;

  /**
   * Main breaker, wiring, and connectors, in ohms. A rough figure, chosen so the total matches
   * WPILib's default of 20 milliohms.
   */
  public static final double WIRING_RESISTANCE_OHMS = 0.008;

  /**
   * Everything between the battery's chemistry and the robot's electronics, in ohms. Real batteries
   * also gain resistance as they empty; this model keeps it fixed.
   */
  public static final double RESISTANCE_OHMS = BATTERY_RESISTANCE_OHMS + WIRING_RESISTANCE_OHMS;

  /** Steady draw from the controller, radio, cameras, and sensors. A rough estimate. */
  public static final double BASE_LOAD_AMPS = 3.0;

  /**
   * The ES17-12's rated capacity, amp-hours. That rating is for a gentle 0.9 A draw over 20 hours,
   * which no robot comes close to.
   */
  public static final double RATED_CAPACITY_AH = 18.0;

  /**
   * What the battery actually delivers at match-like currents, amp-hours. Use this when simulating
   * charge. The ES17-12 datasheet's discharge table gives 8.5 Ah at 51 A and 10.2 Ah at 41 A, so
   * about 9 Ah at a 50 A average.
   *
   * <p>One number is a simplification. The datasheet only tests steady draws, so this is a fair
   * figure for average use, not for a single hard push.
   */
  public static final double MATCH_CAPACITY_AH = 9.0;

  /**
   * SystemCore's default brownout thresholds. Below BROWNOUT_VOLTS the robot browns out, and it
   * stays that way until the voltage climbs back above RECOVERY_VOLTS. The gap keeps it from
   * flickering in and out. RobotController.setBrownoutVoltages can change both.
   */
  public static final double BROWNOUT_VOLTS = 6.75;

  public static final double RECOVERY_VOLTS = 7.25;

  /**
   * The most power a full battery can ever deliver, FULL_VOLTS^2 / (4 * RESISTANCE_OHMS), about
   * 2000 W, reached when the voltage has sagged to half. It shrinks as the battery drains. Four
   * drive motors launching hard with no supply limit can ask for several times that, and then no
   * voltage satisfies them: it just keeps falling until the robot browns out. A supply current
   * limit keeps the demand under this ceiling.
   */
  public static final double MAX_POWER_WATTS = FULL_VOLTS * FULL_VOLTS / (4 * RESISTANCE_OHMS);

  private final double capacityAh;
  private final double startingCharge;
  private double ampHoursUsed = 0.0;

  /** A full battery that never runs down, for when charge isn't what's being studied. */
  public Battery() {
    this(Double.POSITIVE_INFINITY, 1.0);
  }

  /**
   * @param capacityAh amp-hours when full. Usually MATCH_CAPACITY_AH; RATED_CAPACITY_AH runs down
   *     about half as fast as a real battery under robot loads. Double.POSITIVE_INFINITY never runs
   *     down.
   * @param startingCharge how charged it is to begin with, from 0 (flat) to 1 (full)
   */
  public Battery(double capacityAh, double startingCharge) {
    if (!(capacityAh > 0.0)) {
      throw new IllegalArgumentException("capacityAh must be positive, got " + capacityAh);
    }
    if (startingCharge < 0.0 || startingCharge > 1.0) {
      throw new IllegalArgumentException(
          "startingCharge must be between 0 and 1, got " + startingCharge);
    }
    this.capacityAh = capacityAh;
    this.startingCharge = startingCharge;
  }

  /** Records {@code amps} drawn for {@code dtSeconds}, running the battery down. */
  public void draw(double amps, double dtSeconds) {
    ampHoursUsed += amps * dtSeconds / 3600.0;
  }

  public double getAmpHoursUsed() {
    return ampHoursUsed;
  }

  /** How charged the battery is now, from 0 (flat) to 1 (full). */
  public double getStateOfCharge() {
    // An infinite capacity divides to zero here, so the charge never moves.
    return Math.clamp(startingCharge - ampHoursUsed / capacityAh, 0.0, 1.0);
  }

  /** Voltage with no load, which falls as the battery drains. */
  public double getRestingVoltage() {
    return restingVoltage(getStateOfCharge());
  }

  /** Voltage at the robot's terminals while it draws {@code totalAmps}. */
  public double getLoadedVoltage(double totalAmps) {
    return Math.max(0.0, getRestingVoltage() - totalAmps * RESISTANCE_OHMS);
  }

  /** Resting voltage at a given state of charge, from 0 to 1. */
  public static double restingVoltage(double stateOfCharge) {
    return EMPTY_VOLTS + (FULL_VOLTS - EMPTY_VOLTS) * stateOfCharge;
  }
}
