package frc.robot.subsystems.autotuner_bridge;

/**
 * Hand-edited registry for the Autotuner dashboard (see Autotuner/ at the repo root). Add a
 * {@link MechanismRegistration} here for whichever single mechanism you're actively tuning, then
 * flip {@link #ENABLED} on. Leave it off and empty otherwise — this bridge takes direct voltage
 * and Motion Magic control of the motor it's pointed at, with no interaction with whatever command
 * logic a real subsystem would normally apply.
 *
 * <p>Do not register a CAN ID here that a real subsystem in RobotContainer is also driving (e.g.
 * don't register IntakePivot's motor here while {@code intakePivot = new
 * IntakePivot(new IntakePivotIOTalonFX())} is also active) — two controllers sending control
 * requests to the same TalonFX will fight each other. Tune via this bridge during the window where
 * the real subsystem constructor is still commented out in RobotContainer, same as the existing
 * "// intakePivot = new IntakePivot(...)" pattern already used for mechanisms not yet wired up.
 */
public final class AutotunerBridgeConstants {
  private AutotunerBridgeConstants() {}

  /** Master switch. Only runs anything while this is true AND the robot is in Test mode. */
  public static final boolean ENABLED = false;

  /**
   * @param expectedGearRatio Read this once, yourself, from the mechanism's real
   *     {@code *Constants.java} file when you set up a tuning session, so the dashboard can
   *     cross-check the gear ratio the person at the robot types in against it automatically —
   *     nobody has to re-type the code's value into the dashboard live.
   */
  public record MechanismRegistration(
      String key,
      int canId,
      String canBus,
      boolean hasCANcoder,
      int cancoderId,
      double expectedGearRatio) {}

  /**
   * Example (commented out): tuning IntakePivot's motor, no CANcoder, code's reduction is 1
   * (see IntakePivotConstants.INTAKE_PIVOT_CONFIG).
   *
   * <pre>
   * new MechanismRegistration("IntakePivot", 34, "rio", false, 0, 1.0)
   * </pre>
   */
  public static final MechanismRegistration[] REGISTERED_MECHANISMS = {};

  /** Safety ceiling regardless of what the dashboard requests — raise deliberately, not by habit. */
  public static final double HARD_VOLT_LIMIT = 10.0;

  /** Position tolerance (rotations) for a Motion Magic test to count as "reached". */
  public static final double MOTION_MAGIC_TEST_EPSILON_ROTATIONS = 0.02;

  /** How close to zero (rotations) counts as "at true zero" for the direction/zero check. */
  public static final double ZERO_POSITION_EPSILON_ROTATIONS = 0.05;

  /** Test voltage automatically applied for the direction/zero check. */
  public static final double DIRECTION_CHECK_VOLTS = 1.0;

  public static final double DIRECTION_CHECK_DURATION_SEC = 0.4;

  /** Window given to the human to move the mechanism by hand during a gear-ratio check. */
  public static final double GEAR_RATIO_CHECK_WINDOW_SEC = 3.0;

  /** Relative tolerance for the gear-ratio check (measured vs. human-expected movement). */
  public static final double GEAR_RATIO_CHECK_TOLERANCE_FRACTION = 0.1;

  /** Relative tolerance between a human-stated gear ratio and the registration's known-good one. */
  public static final double GEAR_RATIO_CODE_MATCH_TOLERANCE_FRACTION = 0.02;

  // --- Automatic kS/kG search ---
  public static final double FF_SEARCH_START_VOLTS = 0.02;
  public static final double FF_SEARCH_STEP_VOLTS = 0.02;
  public static final double FF_SEARCH_DWELL_SEC = 0.25;
  public static final double FF_SEARCH_VELOCITY_THRESHOLD_ROT_PER_SEC = 0.05;

  // --- Automatic kP ladder search (Step 9/10) ---
  public static final double KP_SEARCH_START = 0.02;
  public static final int KP_SEARCH_MAX_TRIALS = 6;
  public static final double KP_SEARCH_TRIAL_TIMEOUT_SEC = 2.0;
  /** If the error crosses the target this many times after first reaching it, call it oscillating. */
  public static final int KP_SEARCH_OSCILLATION_SIGN_CHANGES = 2;
}
