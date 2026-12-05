package frc.robot.subsystems.autotuner_bridge;

/**
 * Everything about *which* mechanism to tune - CAN IDs, followers, CANcoder, gear ratio - is
 * entered live from the dashboard and never lives here; this file is just tuning knobs for the
 * automatic searches. The one global on/off switch lives in {@link frc.robot.Constants#AUTOTUNER_TUNING_MODE}.
 */
public final class AutotunerBridgeConstants {
  private AutotunerBridgeConstants() {}

  /**
   * Safety ceiling regardless of what the dashboard requests - raise deliberately, not by habit.
   */
  public static final double HARD_VOLT_LIMIT = 10.0;

  /** Position tolerance (rotations) for a Motion Magic test to count as "reached". */
  public static final double MOTION_MAGIC_TEST_EPSILON_ROTATIONS = 0.02;

  /** How close to zero (rotations) counts as "at true zero" for the direction/zero check. */
  public static final double ZERO_POSITION_EPSILON_ROTATIONS = 0.05;

  /** Relative tolerance for the hand-move check (measured vs. human-expected movement). */
  public static final double HAND_MOVE_TOLERANCE_FRACTION = 0.07;

  /** Margin kept inside wherever the human marks a soft limit (see "markLimit"). */
  public static final double SOFT_LIMIT_MARGIN_ROTATIONS = 0.1;

  // --- Automatic kS/kG search ---
  public static final double FF_SEARCH_START_VOLTS = 0.02;
  public static final double FF_SEARCH_STEP_VOLTS = 0.02;
  public static final double FF_SEARCH_DWELL_SEC = 0.25;
  public static final double FF_SEARCH_VELOCITY_THRESHOLD_ROT_PER_SEC = 0.05;

  // --- Automatic kP ladder search (Step 9) ---
  public static final double KP_SEARCH_START = 0.02;
  public static final int KP_SEARCH_MAX_TRIALS = 6;
  // 3.0s, not 2.0s: confirmed by direct probe that a working kP for a typical sim mechanism
  // (this project's placeholder MOI/gearing) settles close to, but not quite within, 2.0s - the
  // diagnosis check is a snapshot exactly at this timeout, not "ever converged", so it needs
  // enough margin for a real, slightly slower-than-ideal response to actually finish settling.
  public static final double KP_SEARCH_TRIAL_TIMEOUT_SEC = 3.0;

  /**
   * If the error crosses the target this many times after first reaching it, call it oscillating.
   */
  public static final int KP_SEARCH_OSCILLATION_SIGN_CHANGES = 2;

  // --- Generic sim physics (only used when RobotBase.isSimulation()) ---
  // These are intentionally generic placeholders, not real mechanism specs  -  the point is to
  // give the simulated motor *something* physical to push against so every check in PROCESS.md
  // (zero/direction, kS/kG search, kV/kA measurement, kP search) has real motion to measure,
  // without needing the human to describe the mechanism's mass/length/etc. up front.
  public static final double SIM_MOMENT_OF_INERTIA_KG_M2 = 0.01;
  public static final double SIM_ARM_LENGTH_METERS = 0.5;
  public static final double SIM_ARM_MASS_KG = 4.0;
  public static final double SIM_ARM_MIN_ANGLE_RAD = -4 * Math.PI;
  public static final double SIM_ARM_MAX_ANGLE_RAD = 4 * Math.PI;
  public static final double SIM_ELEVATOR_MASS_KG = 4.0;
  public static final double SIM_ELEVATOR_DRUM_RADIUS_METERS = 0.025;
  public static final double SIM_ELEVATOR_MIN_HEIGHT_METERS = -2.0;
  public static final double SIM_ELEVATOR_MAX_HEIGHT_METERS = 2.0;
}
