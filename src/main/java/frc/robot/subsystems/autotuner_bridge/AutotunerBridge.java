package frc.robot.subsystems.autotuner_bridge;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.VoltageConfigs;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.autotuner_bridge.AutotunerBridgeConstants.MechanismRegistration;
import java.util.ArrayList;
import java.util.List;

/**
 * Robot-side half of the Autotuner dashboard (see Autotuner/ at the repo root for the dashboard,
 * Autotuner/NT_SCHEMA.md for the topic contract this class implements, and Autotuner/PROCESS.md
 * for the tuning procedure it's meant to support).
 *
 * <p>By design, this class — not the person at the robot — runs every scripted test start to
 * finish and does all of the resulting math (gear-ratio cross-check, kS/kG search, kV/kA from
 * measured velocity/acceleration, the kP ladder search). The human's job is to trigger a step and
 * answer the handful of questions that genuinely require eyes on the mechanism (did it physically
 * move the expected way, are the soft limits actually inside the true extremes) — never to retype
 * a measurement or do the arithmetic themselves.
 *
 * <p>Does nothing unless {@link AutotunerBridgeConstants#ENABLED} is true, the robot is in Test
 * mode, and at least one {@link MechanismRegistration} is listed — see that file before using
 * this. Every periodic tick where any of those isn't true, every registered mechanism is sent
 * {@link NeutralOut}.
 */
public class AutotunerBridge extends SubsystemBase {
  private final List<MechanismRuntime> mechanisms = new ArrayList<>();

  public AutotunerBridge() {
    for (MechanismRegistration reg : AutotunerBridgeConstants.REGISTERED_MECHANISMS) {
      mechanisms.add(new MechanismRuntime(reg));
    }
  }

  @Override
  public void periodic() {
    boolean active = AutotunerBridgeConstants.ENABLED && DriverStation.isTest();
    for (MechanismRuntime mech : mechanisms) {
      mech.periodic(active);
    }
  }

  private static double clampVolts(double volts, double limit) {
    double lim = Math.min(Math.abs(limit), AutotunerBridgeConstants.HARD_VOLT_LIMIT);
    return Math.max(-lim, Math.min(lim, volts));
  }

  /** Everything needed to drive and report on one mechanism's motor. */
  private static final class MechanismRuntime {
    private final MechanismRegistration reg;
    private final TalonFX talon;
    private final CANcoder cancoder;

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;

    private final NetworkTable table;

    private final VoltageOut voltageOutRequest = new VoltageOut(0);
    private final MotionMagicVoltage motionMagicRequest = new MotionMagicVoltage(0);
    private final NeutralOut neutralRequest = new NeutralOut();

    private Slot0Configs lastAppliedGains = null;
    private MotionMagicConfigs lastAppliedMotionMagic = null;
    private double lastAppliedVoltLimit = Double.NaN;

    private double lastVelocityValue = 0;
    private double lastVelocityTimestamp = -1;
    private double accelRotPerSecSq = 0;

    private long lastHandledRequestId = -1;
    private TestRun activeTest = null;

    MechanismRuntime(MechanismRegistration reg) {
      this.reg = reg;
      talon = new TalonFX(reg.canId(), reg.canBus());
      cancoder = reg.hasCANcoder() ? new CANcoder(reg.cancoderId(), reg.canBus()) : null;

      position = talon.getPosition();
      velocity = talon.getVelocity();
      appliedVolts = talon.getMotorVoltage();
      supplyCurrent = talon.getSupplyCurrent();
      BaseStatusSignal.setUpdateFrequencyForAll(50, position, velocity, appliedVolts, supplyCurrent);

      table = NetworkTableInstance.getDefault().getTable("Autotuner").getSubTable(reg.key());
      table.getEntry("registered").setBoolean(true);
      table.getEntry("controlMode").setString("Disabled");
      table.getEntry("expectedGearRatio").setDouble(reg.expectedGearRatio());
      publishSoftLimits();
    }

    /** One-time (and on-demand via the "refreshConfig" test) read of the soft limits set in Tuner. */
    private void publishSoftLimits() {
      SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
      talon.getConfigurator().refresh(limits);
      table.getEntry("softLimitForwardRotations").setDouble(limits.ForwardSoftLimitThreshold);
      table.getEntry("softLimitReverseRotations").setDouble(limits.ReverseSoftLimitThreshold);
      table.getEntry("softLimitForwardEnabled").setBoolean(limits.ForwardSoftLimitEnable);
      table.getEntry("softLimitReverseEnabled").setBoolean(limits.ReverseSoftLimitEnable);
    }

    void periodic(boolean globallyActive) {
      boolean connected = BaseStatusSignal.refreshAll(position, velocity, appliedVolts, supplyCurrent).isOK();

      double pos = position.getValueAsDouble();
      double vel = velocity.getValueAsDouble();
      double now = Timer.getFPGATimestamp();
      if (lastVelocityTimestamp > 0) {
        accelRotPerSecSq = (vel - lastVelocityValue) / (now - lastVelocityTimestamp);
      }
      lastVelocityValue = vel;
      lastVelocityTimestamp = now;

      table.getEntry("connected").setBoolean(connected);
      table.getEntry("positionRotations").setDouble(pos);
      table.getEntry("velocityRotPerSec").setDouble(vel);
      table.getEntry("accelRotPerSecSq").setDouble(accelRotPerSecSq);
      table.getEntry("appliedVolts").setDouble(appliedVolts.getValueAsDouble());
      table.getEntry("supplyCurrentAmps").setDouble(supplyCurrent.getValueAsDouble());
      table.getEntry("rawSensorRotations")
          .setDouble(
              cancoder != null
                  ? cancoder.getPosition().getValueAsDouble()
                  : talon.getRotorPosition().getValueAsDouble());

      boolean estop = table.getEntry("estop").getBoolean(false);
      boolean active = globallyActive && !estop;

      if (!active) {
        talon.setControl(neutralRequest);
        table.getEntry("controlMode").setString("Disabled");
        activeTest = null;
        return;
      }

      applyLiveConfigIfChanged();

      if (activeTest != null) {
        runActiveTest(pos, vel, now);
        return;
      }

      Long requestId = AutotunerJson.getLong(table.getEntry("runTestRequest").getString(""), "requestId");
      if (requestId != null && requestId != lastHandledRequestId) {
        lastHandledRequestId = requestId;
        String requestJson = table.getEntry("runTestRequest").getString("");
        if ("refreshConfig".equals(AutotunerJson.getString(requestJson, "kind"))) {
          publishSoftLimits();
          table
              .getEntry("lastTestResult")
              .setString(
                  AutotunerJson.object(
                      "requestId", requestId, "kind", "refreshConfig", "pass", true, "message",
                      "Soft limits re-read from the motor controller."));
          return;
        }
        startTest(requestId, requestJson, pos, now);
        runActiveTest(pos, vel, now);
        return;
      }

      String mode = table.getEntry("controlMode").getString("Disabled");
      double voltLimit = table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT);
      switch (mode) {
        case "VoltageOut" -> {
          double commanded = clampVolts(table.getEntry("voltageCommandVolts").getDouble(0), voltLimit);
          talon.setControl(voltageOutRequest.withOutput(commanded));
        }
        case "MotionMagicVelocity" -> {
          // Named to match the Phoenix Tuner X control-mode dropdown referenced in PROCESS.md;
          // it drives a profiled position target using the Motion Magic + Slot 0 configs.
          double target = table.getEntry("targetPositionRotations").getDouble(0);
          talon.setControl(motionMagicRequest.withPosition(target));
        }
        default -> talon.setControl(neutralRequest);
      }
    }

    private void applyLiveConfigIfChanged() {
      String gainsJson = table.getEntry("gains").getString(null);
      if (gainsJson != null) {
        Slot0Configs gains = new Slot0Configs();
        gains.kP = orZero(AutotunerJson.getDouble(gainsJson, "kP"));
        gains.kI = orZero(AutotunerJson.getDouble(gainsJson, "kI"));
        gains.kD = orZero(AutotunerJson.getDouble(gainsJson, "kD"));
        gains.kS = orZero(AutotunerJson.getDouble(gainsJson, "kS"));
        gains.kV = orZero(AutotunerJson.getDouble(gainsJson, "kV"));
        gains.kA = orZero(AutotunerJson.getDouble(gainsJson, "kA"));
        gains.kG = orZero(AutotunerJson.getDouble(gainsJson, "kG"));
        if (lastAppliedGains == null || !sameGains(lastAppliedGains, gains)) {
          talon.getConfigurator().apply(gains);
          lastAppliedGains = gains;
        }
      }

      String mmJson = table.getEntry("motionMagicConfig").getString(null);
      if (mmJson != null) {
        MotionMagicConfigs mm = new MotionMagicConfigs();
        mm.MotionMagicCruiseVelocity = orZero(AutotunerJson.getDouble(mmJson, "cruiseVelocity"));
        mm.MotionMagicAcceleration = orZero(AutotunerJson.getDouble(mmJson, "acceleration"));
        if (lastAppliedMotionMagic == null
            || mm.MotionMagicCruiseVelocity != lastAppliedMotionMagic.MotionMagicCruiseVelocity
            || mm.MotionMagicAcceleration != lastAppliedMotionMagic.MotionMagicAcceleration) {
          talon.getConfigurator().apply(mm);
          lastAppliedMotionMagic = mm;
        }
      }

      double voltLimit =
          Math.min(
              table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT),
              AutotunerBridgeConstants.HARD_VOLT_LIMIT);
      if (voltLimit != lastAppliedVoltLimit) {
        VoltageConfigs voltageConfigs = new VoltageConfigs();
        voltageConfigs.PeakForwardVoltage = voltLimit;
        voltageConfigs.PeakReverseVoltage = -voltLimit;
        talon.getConfigurator().apply(voltageConfigs);
        lastAppliedVoltLimit = voltLimit;
      }
    }

    private static boolean sameGains(Slot0Configs a, Slot0Configs b) {
      return a.kP == b.kP
          && a.kI == b.kI
          && a.kD == b.kD
          && a.kS == b.kS
          && a.kV == b.kV
          && a.kA == b.kA
          && a.kG == b.kG;
    }

    private static double orZero(Double d) {
      return d == null ? 0 : d;
    }

    private void startTest(long requestId, String requestJson, double startPosition, double now) {
      String kind = AutotunerJson.getString(requestJson, "kind");
      TestRun test = new TestRun();
      test.requestId = requestId;
      test.kind = kind == null ? "unknown" : kind;
      test.startTime = now;
      test.phaseStart = now;
      test.startPosition = startPosition;

      switch (test.kind) {
        case "gearRatioCheck" -> {
          Double stated = AutotunerJson.getDouble(requestJson, "statedGearRatio");
          Double expected = AutotunerJson.getDouble(requestJson, "expectedUnits");
          test.param1 = expected == null ? 0 : expected;
          test.statedGearRatio = stated == null ? 0 : stated;
          talon.setControl(neutralRequest); // human moves it by hand
        }
        case "directionCheck" -> {
          test.param1 = AutotunerBridgeConstants.DIRECTION_CHECK_VOLTS;
        }
        case "voltageStep" -> {
          Double volts = AutotunerJson.getDouble(requestJson, "volts");
          Double duration = AutotunerJson.getDouble(requestJson, "durationSec");
          test.param1 = volts == null ? 0 : volts;
          test.param2 = duration == null ? 1.0 : duration;
        }
        case "findStaticOrGravityFF" -> {
          test.param1 = AutotunerBridgeConstants.FF_SEARCH_START_VOLTS;
        }
        case "motionMagicStep" -> {
          Double target = AutotunerJson.getDouble(requestJson, "targetPositionRotations");
          test.param1 = target == null ? 0 : target;
          test.param2 = 3.0; // timeout seconds
        }
        case "autoTuneKP" -> {
          Double target = AutotunerJson.getDouble(requestJson, "targetPositionRotations");
          test.param1 = target == null ? 0 : target; // target position
          test.currentKP = AutotunerBridgeConstants.KP_SEARCH_START;
          test.trialCount = 0;
          test.reachedToleranceOnce = false;
          test.lastErrorSign = 0;
          test.signChanges = 0;
          applyKP(test.currentKP);
        }
        default -> test.kind = "unknown";
      }
      activeTest = test;
    }

    private void applyKP(double kp) {
      Slot0Configs gains = lastAppliedGains != null ? lastAppliedGains : new Slot0Configs();
      gains.kP = kp;
      talon.getConfigurator().apply(gains);
      lastAppliedGains = gains;
    }

    private void runActiveTest(double pos, double vel, double now) {
      TestRun test = activeTest;
      double elapsed = now - test.startTime;
      test.maxVel = Math.max(test.maxVel, Math.abs(vel));
      test.maxAccel = Math.max(test.maxAccel, Math.abs(accelRotPerSecSq));

      switch (test.kind) {
        case "gearRatioCheck" -> runGearRatioCheck(test, pos, elapsed);
        case "directionCheck" -> runDirectionCheck(test, pos, vel, elapsed);
        case "voltageStep" -> runVoltageStep(test, elapsed);
        case "findStaticOrGravityFF" -> runFfSearch(test, vel, now);
        case "motionMagicStep" -> runMotionMagicStep(test, pos, elapsed);
        case "autoTuneKP" -> runAutoTuneKP(test, pos, now);
        default -> finishTest(
            false,
            AutotunerJson.object(
                "requestId", test.requestId, "kind", test.kind, "pass", false, "message", "Unknown test kind."),
            test);
      }
    }

    private void runGearRatioCheck(TestRun test, double pos, double elapsed) {
      double expected = test.param1;
      // Objective, automatic cross-check: does the human-stated ratio match the registration's
      // known-good value from the mechanism's own constants file? No re-typing required on their
      // end — we already have both numbers.
      boolean codeMatches =
          Math.abs(test.statedGearRatio - reg.expectedGearRatio())
              <= AutotunerBridgeConstants.GEAR_RATIO_CODE_MATCH_TOLERANCE_FRACTION
                  * Math.max(reg.expectedGearRatio(), 1e-6);
      if (!codeMatches) {
        finishTest(
            false,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", false,
                "message",
                    String.format(
                        "Stated ratio %.4f doesn't match this mechanism's known ratio %.4f from its"
                            + " constants file. Resolve that before testing by hand.",
                        test.statedGearRatio, reg.expectedGearRatio())),
            test);
        return;
      }
      if (elapsed < AutotunerBridgeConstants.GEAR_RATIO_CHECK_WINDOW_SEC) {
        talon.setControl(neutralRequest);
        return;
      }
      double measured = pos - test.startPosition;
      double tolerance =
          AutotunerBridgeConstants.GEAR_RATIO_CHECK_TOLERANCE_FRACTION * Math.max(Math.abs(expected), 1e-6);
      boolean pass = Math.abs(measured - expected) <= tolerance;
      finishTest(
          pass,
          AutotunerJson.object(
              "requestId", test.requestId,
              "kind", test.kind,
              "pass", pass,
              "measuredRotations", measured,
              "message", String.format("Expected ~%.4f rotations, measured %.4f.", expected, measured)),
          test);
    }

    private void runDirectionCheck(TestRun test, double pos, double vel, double elapsed) {
      boolean zeroOk = Math.abs(test.startPosition) <= AutotunerBridgeConstants.ZERO_POSITION_EPSILON_ROTATIONS;
      if (elapsed < AutotunerBridgeConstants.DIRECTION_CHECK_DURATION_SEC) {
        talon.setControl(voltageOutRequest.withOutput(test.param1));
        return;
      }
      String measuredDirection = vel >= 0 ? "positive" : "negative";
      // zeroOk is the only part we can judge objectively; whether the physical mechanism moved
      // the same direction the sensor reports needs the human's eyes — the dashboard asks that as
      // a single follow-up yes/no instead of making them transcribe anything.
      finishTest(
          zeroOk,
          AutotunerJson.object(
              "requestId", test.requestId,
              "kind", test.kind,
              "pass", zeroOk,
              "zeroOk", zeroOk,
              "startPosition", test.startPosition,
              "measuredDirection", measuredDirection,
              "message",
                  zeroOk
                      ? "Position reads ~0 at rest. Sensor reports " + measuredDirection + " motion during the test."
                      : String.format(
                          "Position was %.4f at rest, not ~0 — fix the sensor offset before trusting direction.",
                          test.startPosition)),
          test);
    }

    private void runVoltageStep(TestRun test, double elapsed) {
      double volts =
          clampVolts(test.param1, table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT));
      if (elapsed < test.param2) {
        talon.setControl(voltageOutRequest.withOutput(volts));
        return;
      }
      finishTest(
          true,
          AutotunerJson.object(
              "requestId", test.requestId,
              "kind", test.kind,
              "pass", true,
              "volts", volts,
              "maxVel", test.maxVel,
              "maxAccel", test.maxAccel,
              "message",
                  String.format(
                      "Ran %.2fV for %.2fs — max velocity %.4f rot/s, max accel %.4f rot/s^2.",
                      volts, test.param2, test.maxVel, test.maxAccel)),
          test);
    }

    /** Automatically ramps voltage up from near-zero until the mechanism just starts moving — this is kS/kG. */
    private void runFfSearch(TestRun test, double vel, double now) {
      double elapsedInLevel = now - test.phaseStart;
      talon.setControl(voltageOutRequest.withOutput(test.param1));

      if (elapsedInLevel < AutotunerBridgeConstants.FF_SEARCH_DWELL_SEC) {
        return;
      }

      if (Math.abs(vel) >= AutotunerBridgeConstants.FF_SEARCH_VELOCITY_THRESHOLD_ROT_PER_SEC) {
        double found = Math.round(test.param1 / 0.02) * 0.02;
        finishTest(
            true,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", true,
                "foundVolts", found,
                "message", String.format("Mechanism started moving at %.2fV.", found)),
            test);
        return;
      }

      double voltLimit = table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT);
      test.param1 += AutotunerBridgeConstants.FF_SEARCH_STEP_VOLTS;
      test.phaseStart = now;
      if (test.param1 > voltLimit) {
        finishTest(
            false,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", false,
                "message", "Reached the voltage limit without detecting motion — check wiring/limit before raising it."),
            test);
      }
    }

    private void runMotionMagicStep(TestRun test, double pos, double elapsed) {
      double target = test.param1;
      talon.setControl(motionMagicRequest.withPosition(target));
      double error = target - pos;
      boolean withinTolerance = Math.abs(error) <= AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS;
      if (!withinTolerance && elapsed < test.param2) {
        return;
      }
      finishTest(
          withinTolerance,
          AutotunerJson.object(
              "requestId", test.requestId,
              "kind", test.kind,
              "pass", withinTolerance,
              "finalError", error,
              "message",
                  String.format(
                      "Target %.4f, final error %.4f rotations (tolerance %.4f).",
                      target, error, AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS)),
          test);
    }

    /** Runs a short Motion Magic trial, diagnoses slow/inaccurate/oscillating, and adjusts kP itself. */
    private void runAutoTuneKP(TestRun test, double pos, double now) {
      double target = test.param1;
      talon.setControl(motionMagicRequest.withPosition(target));
      double error = target - pos;
      double elapsedInTrial = now - test.phaseStart;
      boolean withinTolerance = Math.abs(error) <= AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS;

      if (withinTolerance) {
        test.reachedToleranceOnce = true;
      }
      if (test.reachedToleranceOnce) {
        int sign = error > 0 ? 1 : (error < 0 ? -1 : 0);
        if (test.lastErrorSign != 0 && sign != 0 && sign != test.lastErrorSign) {
          test.signChanges++;
        }
        if (sign != 0) test.lastErrorSign = sign;
      }

      boolean oscillating = test.signChanges >= AutotunerBridgeConstants.KP_SEARCH_OSCILLATION_SIGN_CHANGES;
      boolean trialTimedOut = elapsedInTrial >= AutotunerBridgeConstants.KP_SEARCH_TRIAL_TIMEOUT_SEC;

      if (!oscillating && !trialTimedOut) {
        return; // let this trial keep running
      }

      talon.setControl(neutralRequest);

      if (oscillating) {
        double stableKP = test.currentKP / 2.0;
        applyKP(stableKP);
        finishTest(
            true,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", true,
                "diagnosis", "oscillating",
                "finalKP", stableKP,
                "trials", test.trialCount + 1,
                "message",
                    String.format(
                        "kP=%.4f oscillated — backed off to %.4f and stopped there.", test.currentKP, stableKP)),
            test);
        return;
      }

      // Timed out this trial without oscillating.
      boolean accurate = withinTolerance;
      boolean reachedAtAll = test.reachedToleranceOnce;
      test.trialCount++;

      if (accurate) {
        finishTest(
            true,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", true,
                "diagnosis", "converged",
                "finalKP", test.currentKP,
                "trials", test.trialCount,
                "message", String.format("Converged at kP=%.4f after %d trial(s).", test.currentKP, test.trialCount)),
            test);
        return;
      }

      if (test.trialCount >= AutotunerBridgeConstants.KP_SEARCH_MAX_TRIALS) {
        finishTest(
            false,
            AutotunerJson.object(
                "requestId", test.requestId,
                "kind", test.kind,
                "pass", false,
                "diagnosis", reachedAtAll ? "inaccurate" : "tooSlowOrStuck",
                "finalKP", test.currentKP,
                "trials", test.trialCount,
                "message",
                    reachedAtAll
                        ? "Still has steady-state error after the trial budget — kV/kA may be off, or raise"
                            + " kP manually from here."
                        : "Never got close to the target — check Motion Magic cruise velocity/acceleration,"
                            + " or the CANcoder offset, before raising kP further."),
            test);
        return;
      }

      // Not accurate yet and no oscillation seen — double kP and try again.
      test.currentKP *= 2.0;
      test.phaseStart = now;
      test.reachedToleranceOnce = false;
      test.lastErrorSign = 0;
      test.signChanges = 0;
      applyKP(test.currentKP);
    }

    private void finishTest(boolean pass, String resultJson, TestRun test) {
      talon.setControl(neutralRequest);
      table.getEntry("lastTestResult").setString(resultJson);
      activeTest = null;
    }

    /** Mutable scratch state for whichever scripted test is currently running. */
    private static final class TestRun {
      long requestId;
      String kind;
      double startTime;
      double phaseStart;
      double startPosition;
      double param1;
      double param2;
      double maxVel;
      double maxAccel;
      double statedGearRatio;

      // autoTuneKP bookkeeping
      double currentKP;
      int trialCount;
      boolean reachedToleranceOnce;
      int lastErrorSign;
      int signChanges;
    }
  }
}
