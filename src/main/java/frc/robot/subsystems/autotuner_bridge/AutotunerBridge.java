package frc.robot.subsystems.autotuner_bridge;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.SoftwareLimitSwitchConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import edu.wpi.first.wpilibj.simulation.ElevatorSim;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.subsystems.can_watchdog.CANWatchdogConstants.CAN;
import frc.robot.utility.PhoenixUtil;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Robot-side half of the Autotuner dashboard (see Autotuner/ at the repo root for the dashboard,
 * Autotuner/NT_SCHEMA.md for the topic contract this class implements, and Autotuner/PROCESS.md for
 * the tuning procedure it's meant to support).
 *
 * <p>Design rule: automate everything that doesn't genuinely require a human's hands or eyes.
 * Factory reset, current limits, feedback config, soft-limit homing, follower alignment, kS/kG,
 * kV/kA, and kP are all done/measured/decided by this class. The only things left for a human are
 * things no amount of code can know: physically moving the mechanism by a known amount (that's what
 * proves a gear ratio and a sign convention are both right), and the handful of design choices that
 * are preferences, not facts (cruise velocity/acceleration, which mechanism key to call this).
 *
 * <p>Knows nothing about any specific mechanism at compile time. The dashboard sends a minimal
 * one-time "setupRequest" (just CAN ID + bus) for a mechanism key it makes up itself; this class
 * discovers that on NetworkTables and builds the TalonFX handle on the spot, factory-resetting it
 * first. Everything else (gear ratio, followers, a CANcoder) gets added incrementally afterward
 * through further requests, each one self-contained. See {@link frc.robot.Constants#AUTOTUNER_TUNING_MODE}
 * for the one thing that still lives in code: the global on/off switch, which also requires the
 * robot to be enabled in Teleop (not Test - see the comment on {@link #periodic()}).
 */
public class AutotunerBridge extends SubsystemBase {
  private final Map<String, MechanismRuntime> mechanisms = new HashMap<>();

  @Override
  public void periodic() {
    // Teleop, not Test - a dynamically-constructed TalonFX has a confirmed CAN-communication
    // bug in Test mode in this project's sim environment (repeated "Could not transmit CAN
    // Frame" / "CAN frame not received/too-stale" errors, isolated with a minimal reproduction
    // completely outside this class; the identical device construction in Teleop produces zero
    // such errors). See Autotuner/README.md's "Known limitation" section.
    boolean active = frc.robot.Constants.AUTOTUNER_TUNING_MODE && DriverStation.isTeleopEnabled();
    // Published unconditionally (not gated on `active`) so the dashboard knows whether it's
    // talking to a sim robot before registering any mechanism - lets it ask for a simulation-only
    // moment of inertia at Step 0 instead of guessing at a generic placeholder.
    NetworkTableInstance.getDefault()
        .getTable("Autotuner")
        .getEntry("isSimulation")
        .setBoolean(RobotBase.isSimulation());
    // Global, not per-mechanism - lets the dashboard know whether the robot is actually enabled
    // right now by reading telemetry, instead of relying on the human to self-report it. Every
    // dashboard action that needs the robot enabled polls this instead of asking for a checkbox.
    NetworkTableInstance.getDefault().getTable("Autotuner").getEntry("robotEnabled").setBoolean(active);
    // Registering a mechanism just builds the hardware handle (factory reset + config) and talks
    // to the device over CAN - none of that needs the robot enabled, only the tuning switch to be
    // on, so it's deliberately not gated on Teleop-enabled the way driving a mechanism is.
    discoverNewMechanisms(frc.robot.Constants.AUTOTUNER_TUNING_MODE);
    for (MechanismRuntime mech : mechanisms.values()) {
      // CommandScheduler does not call Subsystem.simulationPeriodic() automatically - unlike
      // periodic(), it's not wired into the scheduler loop at all, so sim physics has to be
      // stepped from here instead, every tick periodic() itself runs.
      mech.stepSimPhysics();
      mech.periodic(active);
    }
  }

  private void discoverNewMechanisms(boolean tuningModeOn) {
    NetworkTable autotunerTable = NetworkTableInstance.getDefault().getTable("Autotuner");
    for (String key : autotunerTable.getSubTables()) {
      if (mechanisms.containsKey(key)) {
        continue;
      }
      NetworkTable mechTable = autotunerTable.getSubTable(key);
      String setupJson = mechTable.getEntry("setupRequest").getString(null);
      if (setupJson == null) {
        continue;
      }
      if (!tuningModeOn) {
        mechTable.getEntry("registered").setBoolean(false);
        mechTable.getEntry("setupError").setString("Bridge isn't on - flip Constants.AUTOTUNER_TUNING_MODE.");
        continue;
      }
      try {
        mechanisms.put(key, new MechanismRuntime(key, mechTable, setupJson));
      } catch (Exception e) {
        mechTable.getEntry("setupError").setString("Setup failed: " + e.getMessage());
      }
    }
  }

  private static double clampVolts(double volts, double limit) {
    double lim = Math.min(Math.abs(limit), AutotunerBridgeConstants.HARD_VOLT_LIMIT);
    return Math.max(-lim, Math.min(lim, volts));
  }

  /**
   * A gear ratio of 0 (a blank input field parses to 0, not an error) or a negative/non-finite
   * value would otherwise reach {@code SensorToMechanismRatio}/{@code LinearSystemId} and either
   * throw or silently corrupt the sim model - reject it here instead, with a message a human can
   * actually act on.
   */
  private static boolean isValidRatio(Double v) {
    return v != null && Double.isFinite(v) && v > 0;
  }

  /** One motor added as a follower, plus what we've determined (or assumed) about its alignment. */
  private static final class FollowerInfo {
    final int canId;
    final TalonFX talon;
    final StatusSignal<Angle> position;
    // Retained and mutated in place, same master-config pattern as the leader's masterConfig.
    final TalonFXConfiguration config = new TalonFXConfiguration();
    boolean aligned;

    FollowerInfo(int canId, TalonFX talon, boolean aligned) {
      this.canId = canId;
      this.talon = talon;
      this.position = talon.getPosition();
      this.aligned = aligned;
      // Deliberately not calling setUpdateFrequencyForAll/optimizeBusUtilization here - CTRE's
      // defaults (50Hz for position on CAN 2.0) are plenty for tuning, and in this project's sim
      // environment, explicitly setting a custom signal frequency on a freshly-constructed device
      // permanently breaks it (every later refresh returns RxTimeout, confirmed by direct testing).
    }

    void applyControl(int leaderId) {
      talon.setControl(
          new Follower(
              leaderId, aligned ? MotorAlignmentValue.Aligned : MotorAlignmentValue.Opposed));
    }
  }

  /** Everything needed to drive and report on one dashboard-registered mechanism. */
  private static final class MechanismRuntime {
    private final int canId;
    private final CANBus canBus;
    private final NetworkTable table;
    private final TalonFX talon;
    private final List<FollowerInfo> followers = new ArrayList<>();
    private CANcoder cancoder;
    private String gravityType = "none";
    private double gearRatio = 1.0;
    // Sim-only, human-entered (defaults to the generic placeholder) - real hardware never reads
    // this. Arm/flywheel use it directly as moment of inertia; elevator still uses its own mass
    // placeholder, since "moment of inertia" isn't the parameter ElevatorSim takes.
    private double momentOfInertia = AutotunerBridgeConstants.SIM_MOMENT_OF_INERTIA_KG_M2;

    private final StatusSignal<Angle> position;
    private final StatusSignal<AngularVelocity> velocity;
    private final StatusSignal<Voltage> appliedVolts;
    private final StatusSignal<Current> supplyCurrent;

    // .withUpdateFreqHz(0): every real IO class in this codebase (GenericSuperstructureIOSim,
    // GenericRollersIOSim) sets this to 0 on its control requests - one-shot frame, refreshed by
    // calling setControl() again every loop, instead of CTRE's default (100Hz) background
    // re-transmission of the request. We never matched this.
    private final VoltageOut voltageOutRequest = new VoltageOut(0).withUpdateFreqHz(0);
    private final MotionMagicVoltage motionMagicRequest =
        new MotionMagicVoltage(0).withUpdateFreqHz(0);
    private final NeutralOut neutralRequest = new NeutralOut();

    private boolean invertedApplied = false;
    private NeutralModeValue neutralMode = NeutralModeValue.Brake;
    // Master config, mutated in place and re-applied whole - same pattern as
    // GenericSuperstructureIOSim - instead of separately apply()-ing small standalone config
    // group objects (FeedbackConfigs/CurrentLimitsConfigs/MotorOutputConfigs/VoltageConfigs).
    private final TalonFXConfiguration masterConfig = new TalonFXConfiguration();
    // Matches GenericRollersIOSim's default (followsTalonClosedLoop() == false, never overridden
    // anywhere in this codebase): track the voltage WE commanded for the sim physics step,
    // instead of reading it back through talon.getSimState().getMotorVoltage() - the one thing
    // GenericSuperstructureIOSim does unconditionally, which we matched exactly and confirmed,
    // through direct testing, still reads 0 for a dynamically-registered device in this sim.
    private double lastCommandedVolts = 0;
    private Slot0Configs lastAppliedGains = null;
    private MotionMagicConfigs lastAppliedMotionMagic = null;
    private double lastAppliedVoltLimit = Double.NaN;

    private double lastVelocityValue = 0;
    private double lastVelocityTimestamp = -1;
    private double accelRotPerSecSq = 0;

    private long lastHandledRequestId = -1;
    private TestRun activeTest = null;
    // Set between "Grab starting position" and "Grab ending position" (Step 1's handMoveStart/
    // handMoveEnd) - neither ever commands the motor, so unlike the voltage-driven tests this
    // never needs the robot enabled or disabled either way; it just remembers what was measured
    // at the start until the human clicks to grab the end.
    private PendingHandMoveStart pendingHandMoveStart = null;

    // Generic sim physics - only one of these is non-null, chosen by gravityType.
    private DCMotorSim simFlywheel;
    private SingleJointedArmSim simArm;
    private ElevatorSim simElevator;

    MechanismRuntime(String key, NetworkTable table, String setupJson) {
      this.table = table;

      canId = (int) requireLong(setupJson, "canId");
      String canBusName = AutotunerJson.getString(setupJson, "canBus");
      boolean isDefaultBus = canBusName == null || canBusName.isBlank() || canBusName.equals("rio");
      canBus = new CANBus(isDefaultBus ? "rio" : canBusName);
      String gravity = AutotunerJson.getString(setupJson, "gravityType");
      gravityType = gravity == null ? "none" : gravity;
      Double humanMoi = AutotunerJson.getDouble(setupJson, "momentOfInertia");
      if (humanMoi != null && humanMoi > 0) {
        momentOfInertia = humanMoi;
      }

      // Match the project's existing swerve code: never pass an explicit CANBus for the default
      // bus (just the single-arg constructor).
      talon = isDefaultBus ? new TalonFX(canId) : new TalonFX(canId, canBus);

      // Master-config pattern (same as GenericSuperstructureIOSim): build one complete
      // TalonFXConfiguration in memory and apply it exactly once - no separate blank
      // factory-reset apply, no separate per-group applies. Any field left untouched on a
      // fresh TalonFXConfiguration is already factory-default, so this one apply both
      // configures and resets in a single call. masterConfig is retained and reused for every
      // later live change (gear ratio, neutral mode, volt limit) instead of ever applying a
      // standalone FeedbackConfigs/CurrentLimitsConfigs/MotorOutputConfigs/VoltageConfigs again.
      masterConfig.Feedback.SensorToMechanismRatio = gearRatio;
      masterConfig.CurrentLimits.SupplyCurrentLimit = 40;
      masterConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      masterConfig.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
      masterConfig.MotorOutput.NeutralMode = neutralMode;
      masterConfig.Voltage.PeakForwardVoltage = 5;
      masterConfig.Voltage.PeakReverseVoltage = -5;
      applyMasterConfig();
      table.getEntry("configuredGearRatio").setDouble(gearRatio);
      lastAppliedVoltLimit = 5;
      table.getEntry("voltLimit").setDouble(5);

      position = talon.getPosition();
      velocity = talon.getVelocity();
      appliedVolts = talon.getMotorVoltage();
      supplyCurrent = talon.getSupplyCurrent();
      // Deliberately not calling setUpdateFrequencyForAll/optimizeBusUtilization - CTRE's default
      // signal rates (50Hz for position on CAN 2.0) are plenty for tuning, and in this project's
      // sim environment, explicitly setting a custom signal frequency on a freshly-constructed
      // device permanently breaks it (every later refresh returns RxTimeout - confirmed by direct
      // testing: a bare TalonFX with zero config works fine in sim; the only thing that reproduced
      // the failure in isolation was this one call).

      // CAN.at(...) is the registry every real subsystem's Constants file already calls into
      // (see CANWatchdogConstants) - if this CAN ID was never claimed by any of them, there's no
      // real mechanism to match sim physics to, so say so plainly instead of pretending the
      // placeholder model is anything but a generic guess.
      String knownName =
          CAN.getDevices().stream()
              .filter(d -> d.id() == canId)
              .map(CAN.CANDevice::name)
              .findFirst()
              .orElse(null);
      table.getEntry("knownInCode").setBoolean(knownName != null);
      table.getEntry("knownAsName").setString(knownName == null ? "" : knownName);

      table.getEntry("registered").setBoolean(true);
      table.getEntry("setupError").setString("");
      table.getEntry("simulated").setBoolean(RobotBase.isSimulation());
      table.getEntry("controlMode").setString("Disabled");
      // Not publishSoftLimits() here deliberately - that reads back from the device via the same
      // refresh() CAN round trip already confirmed unreliable elsewhere in this class for a
      // dynamically-constructed device in this sim, and could spuriously cache a limit as enabled
      // that was never actually set. Right after a factory reset, soft limits are definitely
      // disabled - no read-back needed to know that.
      cacheAndPublishSoftLimits(false, 0, false, 0);
      publishFollowers();

      if (RobotBase.isSimulation()) {
        buildSimModel();
      }
    }

    private static long requireLong(String json, String field) {
      Long v = AutotunerJson.getLong(json, field);
      if (v == null) throw new IllegalArgumentException("missing required field \"" + field + "\"");
      return v;
    }

    /**
     * Re-applies the entire retained {@link #masterConfig} in one call. Every live config change
     * (gear ratio, inversion/neutral mode, CANcoder wiring) mutates masterConfig's fields in
     * place and calls this - never a standalone FeedbackConfigs/CurrentLimitsConfigs/
     * MotorOutputConfigs/VoltageConfigs apply by itself.
     */
    private void applyMasterConfig() {
      PhoenixUtil.tryUntilOk(5, () -> talon.getConfigurator().apply(masterConfig, 0.25));
    }

    private void applyFeedbackConfig() {
      if (cancoder != null) {
        masterConfig.Feedback.withRemoteCANcoder(cancoder);
        masterConfig.Feedback.RotorToSensorRatio = gearRatio;
        masterConfig.Feedback.SensorToMechanismRatio = 1.0;
      } else {
        masterConfig.Feedback.SensorToMechanismRatio = gearRatio;
      }
      applyMasterConfig();
      table.getEntry("configuredGearRatio").setDouble(gearRatio);
    }

    private void applyCurrentLimits() {
      masterConfig.CurrentLimits.SupplyCurrentLimit = 40;
      masterConfig.CurrentLimits.SupplyCurrentLimitEnable = true;
      applyMasterConfig();
      for (FollowerInfo follower : followers) {
        follower.config.CurrentLimits.SupplyCurrentLimit = 40;
        follower.config.CurrentLimits.SupplyCurrentLimitEnable = true;
        PhoenixUtil.tryUntilOk(
            5, () -> follower.talon.getConfigurator().apply(follower.config, 0.25));
      }
    }

    private void applyInversion() {
      masterConfig.MotorOutput.Inverted =
          invertedApplied
              ? InvertedValue.Clockwise_Positive
              : InvertedValue.CounterClockwise_Positive;
      masterConfig.MotorOutput.NeutralMode = neutralMode;
      applyMasterConfig();
    }

    // Cached from the last publishSoftLimits() call (set at registration and whenever
    // markLimit/refreshConfig runs) so the voltage-driven searches can check against them every
    // tick without an extra blocking CAN round trip each time.
    private boolean fwdLimitEnabled = false;
    private boolean revLimitEnabled = false;
    private double fwdLimitPos = Double.NaN;
    private double revLimitPos = Double.NaN;

    /**
     * One-time (and on-demand via the "refreshConfig" test) read of the soft limits set on the
     * motor.
     */
    private void publishSoftLimits() {
      SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
      talon.getConfigurator().refresh(limits);
      cacheAndPublishSoftLimits(
          limits.ForwardSoftLimitEnable,
          limits.ForwardSoftLimitThreshold,
          limits.ReverseSoftLimitEnable,
          limits.ReverseSoftLimitThreshold);
    }

    /**
     * Updates the cached fwd/rev fields {@link #atOrPastSoftLimit} checks, and the matching
     * telemetry, directly from values already known in Java - used in sim instead of
     * {@link #publishSoftLimits()}'s {@code refresh()} call, which is the same kind of
     * CAN-round-trip read this project's sim environment can't reliably answer for a
     * dynamically-constructed device (confirmed directly: a soft limit set and then read back
     * this way silently stayed disabled, so the abort check never triggered).
     */
    private void cacheAndPublishSoftLimits(
        boolean fwdEn, double fwdPos, boolean revEn, double revPos) {
      fwdLimitEnabled = fwdEn;
      fwdLimitPos = fwdPos;
      revLimitEnabled = revEn;
      revLimitPos = revPos;
      table.getEntry("softLimitForwardRotations").setDouble(fwdLimitPos);
      table.getEntry("softLimitReverseRotations").setDouble(revLimitPos);
      table.getEntry("softLimitForwardEnabled").setBoolean(fwdLimitEnabled);
      table.getEntry("softLimitReverseEnabled").setBoolean(revLimitEnabled);
    }

    /**
     * True once {@code pos} has reached or passed either marked, enabled soft limit. The
     * automated voltage-driven searches (kS/kG, kV/kA, kP) must never push a mechanism past its
     * marked travel limits under any circumstance, so every one of them checks this before
     * issuing its next command and aborts immediately if it's true, rather than relying solely on
     * the motor controller's own soft-limit enforcement.
     */
    private boolean atOrPastSoftLimit(double pos) {
      if (fwdLimitEnabled && pos >= fwdLimitPos) return true;
      if (revLimitEnabled && pos <= revLimitPos) return true;
      return false;
    }

    private void abortForSoftLimit(TestRun test) {
      talon.setControl(neutralRequest);
      lastCommandedVolts = 0;
      finishTest(
          false,
          AutotunerJson.object(
              "requestId",
              test.requestId,
              "kind",
              test.kind,
              "pass",
              false,
              "message",
              "Stopped automatically - reached a marked soft limit. Check Step 5's soft limits or"
                  + " move the mechanism away from the limit before retrying."),
          test);
    }

    private void publishFollowers() {
      StringBuilder sb = new StringBuilder("[");
      for (int i = 0; i < followers.size(); i++) {
        FollowerInfo f = followers.get(i);
        if (i > 0) sb.append(",");
        sb.append(AutotunerJson.object("canId", f.canId, "aligned", f.aligned));
      }
      sb.append("]");
      table.getEntry("followers").setString(sb.toString());
    }

    private void buildSimModel() {
      DCMotor motor = DCMotor.getKrakenX60(1 + followers.size());
      switch (gravityType) {
        case "Arm_Cosine" -> simArm =
            new SingleJointedArmSim(
                motor,
                gearRatio,
                momentOfInertia,
                AutotunerBridgeConstants.SIM_ARM_LENGTH_METERS,
                AutotunerBridgeConstants.SIM_ARM_MIN_ANGLE_RAD,
                AutotunerBridgeConstants.SIM_ARM_MAX_ANGLE_RAD,
                true,
                0.0);
        case "Elevator_Static" -> simElevator =
            new ElevatorSim(
                motor,
                gearRatio,
                AutotunerBridgeConstants.SIM_ELEVATOR_MASS_KG,
                AutotunerBridgeConstants.SIM_ELEVATOR_DRUM_RADIUS_METERS,
                AutotunerBridgeConstants.SIM_ELEVATOR_MIN_HEIGHT_METERS,
                AutotunerBridgeConstants.SIM_ELEVATOR_MAX_HEIGHT_METERS,
                true,
                0.0);
        default -> simFlywheel =
            new DCMotorSim(
                LinearSystemId.createDCMotorSystem(motor, momentOfInertia, gearRatio), motor);
      }
    }

    // In simulation, these are the ground truth - computed by us, every tick - so telemetry uses
    // them directly instead of round-tripping through BaseStatusSignal.refreshAll(), which this
    // project's sim environment cannot reliably deliver for a device constructed this way (see
    // the long comment on applyFeedbackConfig() for what was tried). Real hardware never touches
    // these fields; it always uses the normal StatusSignal path below.
    private double simMechRotations = Double.NaN;
    private double simMechVelRotPerSec = 0;

    void stepSimPhysics() {
      if (simArm == null && simElevator == null && simFlywheel == null) return;

      double motorVoltage = lastCommandedVolts;
      talon.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
      for (FollowerInfo follower : followers) {
        follower.talon.getSimState().setSupplyVoltage(RobotController.getBatteryVoltage());
      }

      double mechRotations;
      double mechVelRotPerSec;
      if (simArm != null) {
        simArm.setInputVoltage(motorVoltage);
        simArm.update(0.02);
        mechRotations = simArm.getAngleRads() / (2 * Math.PI);
        mechVelRotPerSec = simArm.getVelocityRadPerSec() / (2 * Math.PI);
      } else if (simElevator != null) {
        simElevator.setInputVoltage(motorVoltage);
        simElevator.update(0.02);
        double circumference =
            2 * Math.PI * AutotunerBridgeConstants.SIM_ELEVATOR_DRUM_RADIUS_METERS;
        mechRotations = simElevator.getPositionMeters() / circumference;
        mechVelRotPerSec = simElevator.getVelocityMetersPerSecond() / circumference;
      } else {
        simFlywheel.setInputVoltage(motorVoltage);
        simFlywheel.update(0.02);
        mechRotations = simFlywheel.getAngularPositionRotations();
        mechVelRotPerSec = simFlywheel.getAngularVelocityRadPerSec() / (2 * Math.PI);
      }

      simMechRotations = mechRotations;
      simMechVelRotPerSec = mechVelRotPerSec;

      double rotorRotations = mechRotations * gearRatio;
      double rotorVelRotPerSec = mechVelRotPerSec * gearRatio;
      talon.getSimState().setRawRotorPosition(rotorRotations);
      talon.getSimState().setRotorVelocity(rotorVelRotPerSec);
      if (cancoder != null) {
        cancoder.getSimState().setRawPosition(mechRotations);
        cancoder.getSimState().setVelocity(mechVelRotPerSec);
      }
      for (FollowerInfo follower : followers) {
        double sign = follower.aligned ? 1.0 : -1.0;
        follower.talon.getSimState().setRawRotorPosition(sign * rotorRotations);
        follower.talon.getSimState().setRotorVelocity(sign * rotorVelRotPerSec);
      }
    }

    /**
     * Manually overrides the simulated mechanism's position (zeroing its velocity) - lets a human
     * stand in for "moving it by hand" in sim, where {@link #stepSimPhysics()} otherwise only ever
     * reacts to commanded voltage. Mechanism rotations, same units as {@code positionRotations}.
     */
    void setSimMechanismPosition(double mechRotations) {
      if (simArm != null) {
        simArm.setState(mechRotations * 2 * Math.PI, 0);
      } else if (simElevator != null) {
        double circumference = 2 * Math.PI * AutotunerBridgeConstants.SIM_ELEVATOR_DRUM_RADIUS_METERS;
        simElevator.setState(mechRotations * circumference, 0);
      } else if (simFlywheel != null) {
        simFlywheel.setState(mechRotations * 2 * Math.PI, 0);
      }
      simMechRotations = mechRotations;
      simMechVelRotPerSec = 0;
    }

    void periodic(boolean globallyActive) {
      double pos;
      double vel;
      double volts;
      double current;
      double raw;
      boolean connected;

      if (RobotBase.isSimulation() && !Double.isNaN(simMechRotations)) {
        // Ground truth from our own physics step - see the field comment on simMechRotations.
        // volts in particular must come from lastCommandedVolts, not talon.getSimState()
        // .getMotorVoltage() - that CAN read-back is the same kind confirmed unreliable
        // elsewhere in this class for a dynamically-constructed device in this sim (it silently
        // read back stale/zero regardless of what was actually commanded, which is why the
        // applied-volts graph never moved).
        pos = simMechRotations;
        vel = simMechVelRotPerSec;
        volts = lastCommandedVolts;
        current = 0; // not meaningful here; findSoftLimits/etc. use the sim-bypass path instead
        raw = simMechRotations;
        connected = true;
      } else {
        connected = BaseStatusSignal.refreshAll(position, velocity, appliedVolts, supplyCurrent).isOK();
        pos = position.getValueAsDouble();
        vel = velocity.getValueAsDouble();
        volts = appliedVolts.getValueAsDouble();
        current = supplyCurrent.getValueAsDouble();
        raw = cancoder != null ? cancoder.getPosition().getValueAsDouble() : talon.getRotorPosition().getValueAsDouble();
      }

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
      table.getEntry("appliedVolts").setDouble(volts);
      table.getEntry("supplyCurrentAmps").setDouble(current);
      table.getEntry("rawSensorRotations").setDouble(raw);

      boolean estop = table.getEntry("estop").getBoolean(false);
      boolean active = globallyActive && !estop;

      // Config-only requests - no hardware motion - are handled regardless of enable state, same
      // reasoning as registering a mechanism in the first place (see discoverNewMechanisms()):
      // reading/writing a config over CAN doesn't need the robot enabled, only driving a
      // mechanism does. The hand-move kinds (handMoveStart, handMoveEnd, setZeroOffset,
      // markLimit) are handled here too, for the same reason: none of them ever commands the
      // motor, they only read the position already being refreshed above, so there is nothing
      // unsafe about handling them immediately regardless of whether the robot happens to be
      // enabled or disabled right now.
      try {
        String earlyRequestJson = table.getEntry("runTestRequest").getString("");
        Long earlyRequestId = AutotunerJson.getLong(earlyRequestJson, "requestId");
        if (earlyRequestId != null
            && earlyRequestId != lastHandledRequestId
            && (handleConfigOnlyRequest(earlyRequestId, earlyRequestJson)
                || handleHandMoveRequest(earlyRequestId, earlyRequestJson, pos))) {
          lastHandledRequestId = earlyRequestId;
          return;
        }
      } catch (Exception e) {
        table.getEntry("lastTestResult").setString(
            AutotunerJson.object(
                "requestId", lastHandledRequestId,
                "kind", "error",
                "pass", false,
                "message", "Request failed unexpectedly: " + e.getMessage() + " - check your inputs and try again."));
      }

      if (!active) {
        talon.setControl(neutralRequest);
        lastCommandedVolts = 0;
        table.getEntry("controlMode").setString("Disabled");
        activeTest = null;
        return;
      }

      // Checked before applyLiveConfigIfChanged() on purpose: autoTuneKP manages Slot0's kP
      // itself via applyKP() as it searches, and the dashboard's "gains" NT entry still holds
      // whatever kP it had before the search started (the UI only updates it after the test
      // finishes) - calling applyLiveConfigIfChanged() during an active test would re-sync that
      // stale value over the search's own kP every single tick, fighting it for the test's
      // entire duration.
      // Any bad input (a blank/zero/negative gear ratio, a malformed request, anything) must
      // never escape as an uncaught exception here - this method is called from
      // CommandScheduler.run() every tick, and an exception propagating out of it stops the
      // whole robot program's periodic loop, not just this one test. Validate what we can with
      // a clear message (see isValidRatio()), and catch anything else as a last resort so a
      // mistake in the dashboard only ever fails gracefully.
      try {
        if (activeTest != null) {
          runActiveTest(pos, vel, now);
          return;
        }

        applyLiveConfigIfChanged();

        // Config-only and hand-move-initiation requests are already claimed above, regardless of
        // enable state - anything with a still-unhandled requestId reaching here must be one of
        // the voltage-driven kinds (or an unrecognized one, which startTest() reports cleanly).
        String requestJson = table.getEntry("runTestRequest").getString("");
        Long requestId = AutotunerJson.getLong(requestJson, "requestId");
        if (requestId != null && requestId != lastHandledRequestId) {
          lastHandledRequestId = requestId;
          startTest(requestId, requestJson, now);
          runActiveTest(pos, vel, now);
          return;
        }
      } catch (Exception e) {
        talon.setControl(neutralRequest);
        lastCommandedVolts = 0;
        activeTest = null;
        table.getEntry("lastTestResult").setString(
            AutotunerJson.object(
                "requestId", lastHandledRequestId,
                "kind", "error",
                "pass", false,
                "message", "Test failed unexpectedly: " + e.getMessage() + " - check your inputs and try again."));
        return;
      }

      String mode = table.getEntry("controlMode").getString("Disabled");
      double voltLimit =
          table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT);
      switch (mode) {
        case "VoltageOut" -> {
          double commanded =
              clampVolts(table.getEntry("voltageCommandVolts").getDouble(0), voltLimit);
          talon.setControl(voltageOutRequest.withOutput(commanded));
          lastCommandedVolts = commanded;
        }
        case "MotionMagicVelocity" -> {
          double target = table.getEntry("targetPositionRotations").getDouble(0);
          talon.setControl(motionMagicRequest.withPosition(target));
          lastCommandedVolts = talon.getSimState().getMotorVoltage();
        }
        default -> {
          talon.setControl(neutralRequest);
          lastCommandedVolts = 0;
        }
      }
    }

    /**
     * Handles request kinds that only ever touch config over CAN - never drive the mechanism -
     * so, unlike everything else, these work regardless of whether the robot is enabled. Returns
     * false for any other kind, leaving it to the normal enabled-only dispatch in
     * {@link #periodic(boolean)} below.
     */
    private boolean handleConfigOnlyRequest(long requestId, String requestJson) {
      String kind = AutotunerJson.getString(requestJson, "kind");
      switch (kind == null ? "" : kind) {
        case "refreshConfig" -> {
          publishSoftLimits();
          respond(requestId, kind, true, "Soft limits re-read from the motor controller.");
          return true;
        }
        case "setSimPosition" -> {
          if (!RobotBase.isSimulation()) {
            respond(requestId, kind, false, "Only available in simulation - nothing to override on real hardware.");
            return true;
          }
          Double newPos = AutotunerJson.getDouble(requestJson, "positionRotations");
          if (newPos == null || !Double.isFinite(newPos)) {
            respond(requestId, kind, false, "Give a position in rotations first.");
            return true;
          }
          setSimMechanismPosition(newPos);
          respond(requestId, kind, true, "(sim) Position overridden to " + String.format("%.4f", newPos) + " rotations.");
          return true;
        }
        case "clearLimit" -> {
          String clearWhich = AutotunerJson.getString(requestJson, "which");
          boolean clearFwd = "forward".equals(clearWhich) || "both".equals(clearWhich);
          boolean clearRev = "reverse".equals(clearWhich) || "both".equals(clearWhich);
          boolean newFwdEn = clearFwd ? false : fwdLimitEnabled;
          double newFwdPos = clearFwd || Double.isNaN(fwdLimitPos) ? 0 : fwdLimitPos;
          boolean newRevEn = clearRev ? false : revLimitEnabled;
          double newRevPos = clearRev || Double.isNaN(revLimitPos) ? 0 : revLimitPos;
          SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
          limits.ForwardSoftLimitEnable = newFwdEn;
          limits.ForwardSoftLimitThreshold = newFwdPos;
          limits.ReverseSoftLimitEnable = newRevEn;
          limits.ReverseSoftLimitThreshold = newRevPos;
          PhoenixUtil.tryUntilOk(5, () -> talon.getConfigurator().apply(limits, 0.25));
          cacheAndPublishSoftLimits(newFwdEn, newFwdPos, newRevEn, newRevPos);
          respond(requestId, kind, true, "Cleared " + clearWhich + " soft limit.");
          return true;
        }
        case "setGearRatio" -> {
          Double newRatio = AutotunerJson.getDouble(requestJson, "gearRatio");
          if (!isValidRatio(newRatio)) {
            respond(
                requestId,
                kind,
                false,
                "Gear ratio must be a positive number - got "
                    + (newRatio == null ? "nothing" : newRatio)
                    + ".");
            return true;
          }
          gearRatio = newRatio;
          applyFeedbackConfig();
          if (RobotBase.isSimulation()) buildSimModel();
          respond(requestId, kind, true, "Gear ratio set to " + gearRatio + ".");
          return true;
        }
        case "addCancoder" -> {
          Long cancoderId = AutotunerJson.getLong(requestJson, "cancoderId");
          if (cancoderId != null) {
            cancoder = new CANcoder(cancoderId.intValue(), canBus);
            PhoenixUtil.tryUntilOk(5, () -> cancoder.getConfigurator().apply(new CANcoderConfiguration(), 0.25));
            applyFeedbackConfig();
          }
          respond(requestId, kind, true, "CANcoder " + cancoderId + " added as remote sensor.");
          return true;
        }
        case "setNeutralMode" -> {
          String modeStr = AutotunerJson.getString(requestJson, "mode");
          neutralMode = "Coast".equalsIgnoreCase(modeStr) ? NeutralModeValue.Coast : NeutralModeValue.Brake;
          applyInversion(); // reapplies MotorOutputConfigs, including the neutral mode field
          respond(requestId, kind, true, "Neutral mode set to " + neutralMode + ".");
          return true;
        }
        default -> {
          return false;
        }
      }
    }

    /**
     * Handles the hand-move-based request kinds - handMoveStart, handMoveEnd, setZeroOffset,
     * markLimit. Called unconditionally, regardless of whether the robot is enabled (see the
     * comment in {@link #periodic(boolean)} above): none of these ever commands the motor, they
     * only read/apply config from the position already being refreshed every tick, so there is
     * nothing unsafe about running them immediately whatever the enable state happens to be.
     */
    private boolean handleHandMoveRequest(long requestId, String requestJson, double pos) {
      String kind = AutotunerJson.getString(requestJson, "kind");
      switch (kind == null ? "" : kind) {
        case "handMoveStart" -> {
          Double ratio = AutotunerJson.getDouble(requestJson, "gearRatio");
          Double expected = AutotunerJson.getDouble(requestJson, "expectedUnits");
          if (!isValidRatio(ratio)) {
            respond(
                requestId,
                kind,
                false,
                "Gear ratio must be a positive number - got "
                    + (ratio == null ? "nothing" : ratio)
                    + ".");
            return true;
          }
          if (!ratio.equals(gearRatio)) {
            gearRatio = ratio;
            applyFeedbackConfig();
            if (RobotBase.isSimulation()) buildSimModel();
          }
          // Any follower CAN IDs queued on the earlier "Followers" step ride along on this SAME
          // physical move - one grab-start/grab-end pair answers the gear ratio, direction, AND
          // every follower's alignment at once, instead of making the human repeat the move once
          // per follower. Nothing drives any motor for this; each follower's own sensor is just
          // watched alongside the leader's.
          long[] followerIds = AutotunerJson.getLongArray(requestJson, "followerCanIds");
          PendingHandMoveStart p = new PendingHandMoveStart();
          p.leaderStartPosition = pos;
          p.expectedUnits = expected == null ? 0 : expected;
          for (long followerId : followerIds) {
            TalonFX followerTalon = new TalonFX((int) followerId, canBus);
            FollowerInfo info = new FollowerInfo((int) followerId, followerTalon, true);
            info.config.CurrentLimits.SupplyCurrentLimit = 40;
            info.config.CurrentLimits.SupplyCurrentLimitEnable = true;
            PhoenixUtil.tryUntilOk(5, () -> followerTalon.getConfigurator().apply(info.config, 0.25));
            p.pendingFollowers.add(info);
            p.followerStartPositions.add(info.position.refresh().getValueAsDouble());
          }
          pendingHandMoveStart = p;
          respond(
              requestId,
              kind,
              true,
              String.format(
                  "Starting position grabbed. Move the mechanism about %.3f rotations in"
                      + " whatever direction you want to call \"forward\" (in sim, use the Sim"
                      + " position box), then click \"Grab ending position\".",
                  p.expectedUnits));
          return true;
        }
        case "handMoveEnd" -> {
          PendingHandMoveStart p = pendingHandMoveStart;
          if (p == null) {
            respond(requestId, kind, false, "Grab a starting position first.");
            return true;
          }
          pendingHandMoveStart = null;
          double expected = p.expectedUnits;
          double measured = pos - p.leaderStartPosition;
          double tolerance =
              AutotunerBridgeConstants.HAND_MOVE_TOLERANCE_FRACTION
                  * Math.max(Math.abs(expected), 1e-6);
          boolean magnitudeOk = Math.abs(Math.abs(measured) - Math.abs(expected)) <= tolerance;
          boolean signOk = (measured >= 0) == (expected >= 0);
          // Follower alignment only depends on which way each follower's own sensor moved
          // relative to the leader - still a valid answer regardless of whether the gear ratio
          // itself checked out, since the physical move happened either way.
          AutotunerJson.Raw followersJson = resolvePendingFollowers(p, measured);
          if (magnitudeOk && signOk) {
            respond(
                requestId,
                kind,
                true,
                String.format(
                    "Expected ~%.4f rotations, measured %.4f - gear ratio and direction both"
                        + " confirmed.",
                    expected, measured),
                followersJson);
          } else if (magnitudeOk) {
            invertedApplied = !invertedApplied;
            applyInversion();
            respond(
                requestId,
                kind,
                false,
                "Magnitude matched but direction was backwards - motor inverted automatically."
                    + " Grab a starting position and move it the same way again to confirm.",
                followersJson);
          } else {
            respond(
                requestId,
                kind,
                false,
                String.format(
                    "Expected ~%.4f rotations, measured %.4f - gear ratio looks wrong. Enter a"
                        + " corrected ratio and try again.",
                    expected, measured),
                followersJson);
          }
          return true;
        }
        case "setZeroOffset" -> {
          // Human holds the mechanism at true zero (in sim, the "Sim position" override box
          // stands in for their hands), then clicks the button - makes "here" read as 0, same
          // idea as zeroing a CANcoder offset in Tuner, just driven from the dashboard. No motor
          // output involved, so this runs the instant it's clicked.
          if (RobotBase.isSimulation()) {
            // Zeroes our own ground-truth physics state directly - the same refresh()/apply()
            // CAN round trip the real-hardware branch uses is the kind already confirmed
            // unreliable elsewhere in this class for a dynamically-constructed device here.
            if (simArm != null) simArm.setState(0, simArm.getVelocityRadPerSec());
            else if (simElevator != null) simElevator.setState(0, simElevator.getVelocityMetersPerSecond());
            else if (simFlywheel != null) simFlywheel.setState(0, simFlywheel.getAngularVelocityRadPerSec());
            simMechRotations = 0;
          } else if (cancoder != null) {
            var mag = new com.ctre.phoenix6.configs.MagnetSensorConfigs();
            PhoenixUtil.tryUntilOk(5, () -> cancoder.getConfigurator().refresh(mag, 0.25));
            mag.MagnetOffset -= cancoder.getAbsolutePosition().getValueAsDouble();
            PhoenixUtil.tryUntilOk(5, () -> cancoder.getConfigurator().apply(mag, 0.25));
          } else {
            PhoenixUtil.tryUntilOk(5, () -> talon.setPosition(0.0, 0.25));
          }
          respond(requestId, kind, true, "Zero set at the current position.");
          return true;
        }
        case "markLimit" -> {
          String which = AutotunerJson.getString(requestJson, "which");
          // Human holds the mechanism at the extreme (in sim, via the Sim position box), then
          // clicks the button - no voltage applied, just a position read and a config write, so
          // this runs the instant it's clicked.
          boolean newFwdEn = fwdLimitEnabled;
          double newFwdPos = Double.isNaN(fwdLimitPos) ? 0 : fwdLimitPos;
          boolean newRevEn = revLimitEnabled;
          double newRevPos = Double.isNaN(revLimitPos) ? 0 : revLimitPos;
          // Real hardware refreshes the current config first so the OTHER direction's existing
          // limit (if any) survives the apply() below; in sim that refresh() is the same
          // unreliable CAN round trip already confirmed broken elsewhere in this class, so it
          // builds the new config from our own cached fields instead - never read back.
          if (!RobotBase.isSimulation()) {
            SoftwareLimitSwitchConfigs current = new SoftwareLimitSwitchConfigs();
            PhoenixUtil.tryUntilOk(5, () -> talon.getConfigurator().refresh(current, 0.25));
            newFwdEn = current.ForwardSoftLimitEnable;
            newFwdPos = current.ForwardSoftLimitThreshold;
            newRevEn = current.ReverseSoftLimitEnable;
            newRevPos = current.ReverseSoftLimitThreshold;
          }
          if ("forward".equals(which)) {
            newFwdEn = true;
            newFwdPos = pos - AutotunerBridgeConstants.SOFT_LIMIT_MARGIN_ROTATIONS;
          } else {
            newRevEn = true;
            newRevPos = pos + AutotunerBridgeConstants.SOFT_LIMIT_MARGIN_ROTATIONS;
          }
          SoftwareLimitSwitchConfigs limits = new SoftwareLimitSwitchConfigs();
          limits.ForwardSoftLimitEnable = newFwdEn;
          limits.ForwardSoftLimitThreshold = newFwdPos;
          limits.ReverseSoftLimitEnable = newRevEn;
          limits.ReverseSoftLimitThreshold = newRevPos;
          PhoenixUtil.tryUntilOk(5, () -> talon.getConfigurator().apply(limits, 0.25));
          cacheAndPublishSoftLimits(newFwdEn, newFwdPos, newRevEn, newRevPos);
          respond(
              requestId,
              kind,
              true,
              "Marked " + which + " limit at " + String.format("%.3f", pos) + " (margin already applied).");
          return true;
        }
        default -> {
          return false;
        }
      }
    }

    private void respond(long requestId, String kind, boolean pass, String message) {
      table
          .getEntry("lastTestResult")
          .setString(
              AutotunerJson.object(
                  "requestId", requestId, "kind", kind, "pass", pass, "message", message));
    }

    private void respond(
        long requestId, String kind, boolean pass, String message, AutotunerJson.Raw followers) {
      table
          .getEntry("lastTestResult")
          .setString(
              AutotunerJson.object(
                  "requestId", requestId,
                  "kind", kind,
                  "pass", pass,
                  "followers", followers,
                  "message", message));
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
        masterConfig.Voltage.PeakForwardVoltage = voltLimit;
        masterConfig.Voltage.PeakReverseVoltage = -voltLimit;
        applyMasterConfig();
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

    private void startTest(long requestId, String requestJson, double now) {
      String kind = AutotunerJson.getString(requestJson, "kind");
      TestRun test = new TestRun();
      test.requestId = requestId;
      test.kind = kind == null ? "unknown" : kind;
      test.startTime = now;
      test.phaseStart = now;

      switch (test.kind) {
        case "voltageStep" -> {
          Double volts = AutotunerJson.getDouble(requestJson, "volts");
          Double duration = AutotunerJson.getDouble(requestJson, "durationSec");
          test.param1 = volts == null ? 0 : volts;
          test.param2 = duration == null ? 1.0 : duration;
        }
        case "findStaticOrGravityFF" -> test.param1 =
            AutotunerBridgeConstants.FF_SEARCH_START_VOLTS;
        case "motionMagicStep" -> {
          Double target = AutotunerJson.getDouble(requestJson, "targetPositionRotations");
          double t = target == null ? 0 : target;
          if (atOrPastSoftLimit(t)) {
            test.kind = "unknown";
            test.errorMessage = "Target is at or beyond a marked soft limit - pick a target within range.";
            break;
          }
          test.param1 = t;
          test.param2 = 3.0;
        }
        case "autoTuneKP" -> {
          Double target = AutotunerJson.getDouble(requestJson, "targetPositionRotations");
          double t = target == null ? 0 : target;
          if (atOrPastSoftLimit(t)) {
            test.kind = "unknown";
            test.errorMessage = "Target is at or beyond a marked soft limit - pick a target within range.";
            break;
          }
          test.param1 = t;
          test.currentKP = AutotunerBridgeConstants.KP_SEARCH_START;
          test.trialCount = 0;
          test.reachedToleranceOnce = false;
          test.lastErrorSign = 0;
          test.signChanges = 0;
          test.profileState = null;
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
        case "voltageStep" -> runVoltageStep(test, pos, elapsed);
        case "findStaticOrGravityFF" -> runFfSearch(test, pos, vel, now);
        case "motionMagicStep" -> runMotionMagicStep(test, pos, vel, elapsed);
        case "autoTuneKP" -> runAutoTuneKP(test, pos, vel, now);
        default -> finishTest(
            false,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                false,
                "message",
                test.errorMessage != null ? test.errorMessage : "Unknown test kind."),
            test);
      }
    }

    /**
     * Determines alignment for every follower that rode along on a handMoveStart/handMoveEnd
     * pair, from the same leader delta already measured for the gear-ratio check. Adds each to
     * {@code followers} and returns a JSON array ({@code [{"canId":.., "aligned":..}, ...]}) for
     * the response - {@code []} if none were given.
     */
    private AutotunerJson.Raw resolvePendingFollowers(PendingHandMoveStart p, double leaderDelta) {
      StringBuilder arr = new StringBuilder("[");
      for (int i = 0; i < p.pendingFollowers.size(); i++) {
        FollowerInfo info = p.pendingFollowers.get(i);
        // In sim, a follower isn't wired into stepSimPhysics() until it's added to `followers`
        // below - it never actually moves during the wait, so a measured delta here would just
        // be a meaningless function of the leader's move sign, not a real answer. Same reasoning
        // as the pre-consolidation sim bypass: assume aligned, since nothing independently
        // simulates the real answer. Real hardware still measures it for real.
        boolean aligned;
        if (RobotBase.isSimulation()) {
          aligned = true;
        } else {
          double followerDelta = info.position.refresh().getValueAsDouble() - p.followerStartPositions.get(i);
          aligned = (leaderDelta >= 0) == (followerDelta >= 0);
        }
        info.aligned = aligned;
        info.applyControl(canId);
        followers.add(info);
        if (i > 0) arr.append(",");
        arr.append(AutotunerJson.object("canId", info.canId, "aligned", aligned));
      }
      if (!p.pendingFollowers.isEmpty()) {
        applyCurrentLimits();
        if (RobotBase.isSimulation()) buildSimModel();
        publishFollowers();
      }
      return AutotunerJson.raw(arr.append("]").toString());
    }

    private void runVoltageStep(TestRun test, double pos, double elapsed) {
      if (atOrPastSoftLimit(pos)) {
        abortForSoftLimit(test);
        return;
      }
      double volts =
          clampVolts(
              test.param1,
              table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT));
      if (elapsed < test.param2) {
        talon.setControl(voltageOutRequest.withOutput(volts));
        lastCommandedVolts = volts;
        return;
      }
      finishTest(
          true,
          AutotunerJson.object(
              "requestId",
              test.requestId,
              "kind",
              test.kind,
              "pass",
              true,
              "volts",
              volts,
              "maxVel",
              test.maxVel,
              "maxAccel",
              test.maxAccel,
              "message",
              String.format(
                  "Ran %.2fV for %.2fs - max velocity %.4f rot/s, max accel %.4f rot/s^2.",
                  volts, test.param2, test.maxVel, test.maxAccel)),
          test);
    }

    private void runFfSearch(TestRun test, double pos, double vel, double now) {
      if (atOrPastSoftLimit(pos)) {
        abortForSoftLimit(test);
        return;
      }
      talon.setControl(voltageOutRequest.withOutput(test.param1));
      lastCommandedVolts = test.param1;

      // Checked every tick, not just once at the end of each dwell window - otherwise, once it
      // actually starts moving partway through a dwell, it keeps accelerating under that same
      // voltage for however much of the 0.25s window is left before this ever notices, moving
      // far more than the slightest bit. Stopping the instant it crosses the threshold is the
      // whole point of a "just barely moving" measurement.
      if (Math.abs(vel) >= AutotunerBridgeConstants.FF_SEARCH_VELOCITY_THRESHOLD_ROT_PER_SEC) {
        double found = Math.round(test.param1 / 0.02) * 0.02;
        finishTest(
            true,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                true,
                "foundVolts",
                found,
                "message",
                String.format("Mechanism started moving at %.2fV.", found)),
            test);
        return;
      }

      double elapsedInLevel = now - test.phaseStart;
      if (elapsedInLevel < AutotunerBridgeConstants.FF_SEARCH_DWELL_SEC) {
        return;
      }

      double voltLimit =
          table.getEntry("voltLimit").getDouble(AutotunerBridgeConstants.HARD_VOLT_LIMIT);
      test.param1 += AutotunerBridgeConstants.FF_SEARCH_STEP_VOLTS;
      test.phaseStart = now;
      if (test.param1 > voltLimit) {
        finishTest(
            false,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                false,
                "message",
                "Reached the voltage limit without detecting motion - check wiring/limit before"
                    + " raising it."),
            test);
      }
    }

    /**
     * Sim-only stand-in for Motion Magic's internal closed loop, same idea as
     * GenericRollersIOSim's Java-side velocity feedforward+kP loop: CTRE's own closed-loop
     * voltage output isn't trustworthy for a dynamically-registered device's physics step (same
     * root cause the open-loop voltage tests worked around), so generate a real trapezoidal
     * profile ourselves (mirroring what Motion Magic does internally) and drive it with a
     * feedforward+PD controller, instead of trusting {@code getMotorVoltage()}. Real hardware
     * never calls this - the real {@code motionMagicRequest} is still sent to the device either
     * way, for telemetry/behavior parity.
     */
    private double simProfiledVolts(TestRun test, double target, double pos, double vel) {
      Slot0Configs g = lastAppliedGains != null ? lastAppliedGains : new Slot0Configs();
      double cruiseVel =
          lastAppliedMotionMagic != null && lastAppliedMotionMagic.MotionMagicCruiseVelocity > 0
              ? lastAppliedMotionMagic.MotionMagicCruiseVelocity
              : 2.0;
      double accel =
          lastAppliedMotionMagic != null && lastAppliedMotionMagic.MotionMagicAcceleration > 0
              ? lastAppliedMotionMagic.MotionMagicAcceleration
              : 4.0;
      var profile =
          new edu.wpi.first.math.trajectory.TrapezoidProfile(
              new edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints(cruiseVel, accel));
      if (test.profileState == null) {
        test.profileState = new edu.wpi.first.math.trajectory.TrapezoidProfile.State(pos, 0);
      }
      double prevProfileVel = test.profileState.velocity;
      // calculate(t, current, goal) - current and goal were swapped here before, which made the
      // profile treat the target as the starting point and the mechanism's actual state as the
      // goal, producing a profileState frozen near the target every tick.
      test.profileState =
          profile.calculate(
              0.02,
              test.profileState,
              new edu.wpi.first.math.trajectory.TrapezoidProfile.State(target, 0));
      double profileAccel = (test.profileState.velocity - prevProfileVel) / 0.02;

      double ff =
          switch (gravityType) {
            case "Arm_Cosine" -> g.kG * Math.cos(pos * 2 * Math.PI);
            case "Elevator_Static" -> g.kG;
            default -> g.kS * Math.signum(test.profileState.velocity);
          };
      ff += g.kV * test.profileState.velocity + g.kA * profileAccel;
      double correction =
          g.kP * (test.profileState.position - pos) + g.kD * (test.profileState.velocity - vel);
      return clampVolts(ff + correction, 12);
    }

    private void runMotionMagicStep(TestRun test, double pos, double vel, double elapsed) {
      if (atOrPastSoftLimit(pos)) {
        abortForSoftLimit(test);
        return;
      }
      double target = test.param1;
      talon.setControl(motionMagicRequest.withPosition(target));
      lastCommandedVolts =
          RobotBase.isSimulation()
              ? simProfiledVolts(test, target, pos, vel)
              : talon.getSimState().getMotorVoltage();
      double error = target - pos;
      boolean withinTolerance =
          Math.abs(error) <= AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS;
      if (!withinTolerance && elapsed < test.param2) {
        return;
      }
      finishTest(
          withinTolerance,
          AutotunerJson.object(
              "requestId",
              test.requestId,
              "kind",
              test.kind,
              "pass",
              withinTolerance,
              "finalError",
              error,
              "message",
              String.format(
                  "Target %.4f, final error %.4f rotations (tolerance %.4f).",
                  target, error, AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS)),
          test);
    }

    private void runAutoTuneKP(TestRun test, double pos, double vel, double now) {
      if (atOrPastSoftLimit(pos)) {
        abortForSoftLimit(test);
        return;
      }
      double target = test.param1;
      talon.setControl(motionMagicRequest.withPosition(target));
      lastCommandedVolts =
          RobotBase.isSimulation()
              ? simProfiledVolts(test, target, pos, vel)
              : talon.getSimState().getMotorVoltage();
      double error = target - pos;
      double elapsedInTrial = now - test.phaseStart;
      boolean withinTolerance =
          Math.abs(error) <= AutotunerBridgeConstants.MOTION_MAGIC_TEST_EPSILON_ROTATIONS;

      if (withinTolerance) test.reachedToleranceOnce = true;
      if (test.reachedToleranceOnce) {
        int sign = error > 0 ? 1 : (error < 0 ? -1 : 0);
        if (test.lastErrorSign != 0 && sign != 0 && sign != test.lastErrorSign) {
          test.signChanges++;
        }
        if (sign != 0) test.lastErrorSign = sign;
      }

      boolean oscillating =
          test.signChanges >= AutotunerBridgeConstants.KP_SEARCH_OSCILLATION_SIGN_CHANGES;
      boolean trialTimedOut =
          elapsedInTrial >= AutotunerBridgeConstants.KP_SEARCH_TRIAL_TIMEOUT_SEC;
      if (!oscillating && !trialTimedOut) return;

      talon.setControl(neutralRequest);
      lastCommandedVolts = 0;

      if (oscillating) {
        double stableKP = test.currentKP / 2.0;
        applyKP(stableKP);
        finishTest(
            true,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                true,
                "diagnosis",
                "oscillating",
                "finalKP",
                stableKP,
                "trials",
                test.trialCount + 1,
                "message",
                String.format(
                    "kP=%.4f oscillated - backed off to %.4f and stopped there.",
                    test.currentKP, stableKP)),
            test);
        return;
      }

      boolean accurate = withinTolerance;
      boolean reachedAtAll = test.reachedToleranceOnce;
      test.trialCount++;

      if (accurate) {
        finishTest(
            true,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                true,
                "diagnosis",
                "converged",
                "finalKP",
                test.currentKP,
                "trials",
                test.trialCount,
                "message",
                String.format(
                    "Converged at kP=%.4f after %d trial(s).", test.currentKP, test.trialCount)),
            test);
        return;
      }

      if (test.trialCount >= AutotunerBridgeConstants.KP_SEARCH_MAX_TRIALS) {
        finishTest(
            false,
            AutotunerJson.object(
                "requestId",
                test.requestId,
                "kind",
                test.kind,
                "pass",
                false,
                "diagnosis",
                reachedAtAll ? "inaccurate" : "tooSlowOrStuck",
                "finalKP",
                test.currentKP,
                "trials",
                test.trialCount,
                "message",
                reachedAtAll
                    ? "Still has steady-state error after the trial budget - kV/kA may be off, or"
                        + " raise kP manually from here."
                    : "Never got close to the target - check Motion Magic cruise"
                        + " velocity/acceleration, or the CANcoder offset, before raising kP"
                        + " further."),
            test);
        return;
      }

      test.currentKP *= 2.0;
      test.phaseStart = now;
      test.reachedToleranceOnce = false;
      test.lastErrorSign = 0;
      test.signChanges = 0;
      test.profileState = null;
      applyKP(test.currentKP);
    }

    private void finishTest(boolean pass, String resultJson, TestRun test) {
      talon.setControl(neutralRequest);
      lastCommandedVolts = 0;
      table.getEntry("lastTestResult").setString(resultJson);
      activeTest = null;
    }

    /** Mutable scratch state for whichever scripted test is currently running. */
    private static final class TestRun {
      long requestId;
      String kind;
      // Set when startTest() rejects bad input (kind set to "unknown" to fail immediately) -
      // the default case in runActiveTest's dispatch uses this instead of a generic message.
      String errorMessage;
      double startTime;
      double phaseStart;
      double param1;
      double param2;
      double maxVel;
      double maxAccel;
      int phase;

      // autoTuneKP bookkeeping
      double currentKP;
      int trialCount;
      boolean reachedToleranceOnce;
      int lastErrorSign;
      int signChanges;

      // motionMagicStep/autoTuneKP sim-only bookkeeping: the Java-side trapezoidal profile state
      // standing in for Motion Magic's internal profile generator (see simProfiledVolts()).
      edu.wpi.first.math.trajectory.TrapezoidProfile.State profileState;
    }

    /**
     * Scratch state captured by "Grab starting position" (handMoveStart) and consumed by "Grab
     * ending position" (handMoveEnd) - the human moves the mechanism by hand in between, with no
     * robot state change required either way, since neither request ever commands the motor.
     */
    private static final class PendingHandMoveStart {
      double leaderStartPosition;
      Double expectedUnits;
      // Followers whose alignment gets determined from the SAME physical move as the gear-ratio
      // check - one grab-start/grab-end pair answers both questions at once, rather than making
      // the human repeat the move once per follower.
      final List<FollowerInfo> pendingFollowers = new ArrayList<>();
      final List<Double> followerStartPositions = new ArrayList<>();
    }
  }
}
