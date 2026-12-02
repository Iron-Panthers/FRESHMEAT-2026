package frc.robot.subsystems.pivotvator.pivotvator_pivot;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.math.util.Units;
import frc.robot.lib.generic_subsystems.superstructure.GenericSuperstructure;
import frc.robot.lib.generic_subsystems.superstructure.GenericSuperstructureIO;
import frc.robot.utility.LoggableMechanism3d;
import java.util.Optional;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

public class PivotvatorPivot extends GenericSuperstructure<PivotvatorPivot.PivotvatorPivotTarget>
    implements LoggableMechanism3d {
  private final java.util.ArrayList<Double> speedIntervalReadings = new java.util.ArrayList<>();
  private final java.util.ArrayList<Double> supplyCurrentIntervalReadings =
      new java.util.ArrayList<>();

  public enum PivotvatorPivotTarget implements GenericSuperstructure.PositionTarget {
    // put values

    //ailsa told me to replace the values with .empty and maxcrusievelcoity
    IDLE(0.1, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.empty()),
    STOW(0.25, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.empty()),
    TEST_45(0.125, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_90(0.25, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_135(0.375, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_180(0.5, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_225(0.625, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_270(0.75, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_315(0.875, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414)),
    TEST_360(1.0, PivotvaterPivotConstants.SUPPLY_CURRENT_LIMIT_AMPS, Optional.of(0.24414));

    private static final double EPSILON = PivotvatorPivotConstants.POSITION_TARGET_EPSILON;
    private double position;
    private double supplyCurrentLimit;
    private Optional<Double> maxCruiseVelocity;

    public double getEpsilon() {
      return EPSILON;
    }

    public double getPosition() {
      return position;
    }

    public double getSupplyCurrentLimit() {
      return supplyCurrentLimit;
    }

    public Optional<Double> getMaxCruiseVelocity() {
      return maxCruiseVelocity;
    }

    private PivotvatorPivotTarget(
        double position, double supplyCurrentLimit, Optional<Double> maxCruiseVelocity) {
      this.position = position;
      this.supplyCurrentLimit = supplyCurrentLimit;
      this.maxCruiseVelocity = maxCruiseVelocity;
    }
  }

  public PivotvatorPivot(GenericSuperstructureIO io) {
    super("Pivotvator/Pivotvator Pivot", io);
    setPositionTarget(PivotvatorPivotTarget.STOW);
    setControlMode(ControlMode.STOP);
  }

  public LoggableMechanism3d loggableMechanism3dParent = null;
  public ProfiledPIDController pidController =
      new ProfiledPIDController(
          PivotvatorPivotConstants.GAINS.kP(),
          PivotvatorPivotConstants.GAINS.kI(),
          PivotvatorPivotConstants.GAINS.kD(),
          new Constraints(
              PivotvatorPivotConstants.MOTION_MAGIC_CONFIG.cruiseVelocity(),
              PivotvatorPivotConstants.MOTION_MAGIC_CONFIG.acceleration()));

  private PivotvatorPivotTarget lastTarget = null;

  @Override
  public void setPositionTarget(PivotvatorPivotTarget target) {
    if (target != lastTarget && target.getMaxCruiseVelocity().isPresent()) {
      pidController.reset(getPosition());
    }
    lastTarget = target;
    super.setPositionTarget(target);
  }

  @Override
  public void periodic() {
    super.periodic();
    if (getPositionTarget().getMaxCruiseVelocity().isPresent()
        && getControlMode() != ControlMode.ZEROING) {
      pidController.setConstraints(
          new Constraints(
              getPositionTarget().getMaxCruiseVelocity().get(),
              PivotvatorPivotConstants.MOTION_MAGIC_CONFIG.acceleration()));
      pidController.setGoal(getPositionTarget().getPosition());
      pidController.calculate(getPosition());
      superstructureIO.runPosition(pidController.getSetpoint().position);
    }
    Logger.recordOutput(
        "Pivotvator/Pivotvator Pivot/Position Target Rotations", getPositionTarget().getPosition());
    Logger.recordOutput(
        "Pivotvator/Pivotvator Pivot/Position Target Rotations Pid",
        pidController.getSetpoint().position);
  }

  @Override
  public void setParent(LoggableMechanism3d parent) {
    if (parent == null) {
      throw new IllegalArgumentException("parent cannot be null");
    }
    if (parent == this) {
      throw new IllegalArgumentException("parent cannot be itself");
    }
    this.loggableMechanism3dParent = parent;
  }

  public void resetTestState() {
    speedIntervalReadings.clear();
    supplyCurrentIntervalReadings.clear();
  }

  public String runTestLogger(double testStartTime, double currentTime, boolean isNextTransition) {
    if (testStartTime == -1) {
      testStartTime = currentTime;
    }
    double currentSpeed = inputs.velocityRotPerSec;
    double currentSupplyCurrent = inputs.supplyCurrentAmps;
    speedIntervalReadings.add(currentSpeed);
    supplyCurrentIntervalReadings.add(currentSupplyCurrent);

    if (isNextTransition) {
      double sumSpeed = 0;
      double sumSupplyCurrent = 0;
      for (double val : speedIntervalReadings) {
        sumSpeed += val;
      }
      for (double val : supplyCurrentIntervalReadings) {
        sumSupplyCurrent += val;
      }

      double avgSpeed =
          speedIntervalReadings.isEmpty() ? 0 : sumSpeed / speedIntervalReadings.size();
      double avgSupplyCurrent =
          supplyCurrentIntervalReadings.isEmpty()
              ? 0
              : sumSupplyCurrent / supplyCurrentIntervalReadings.size();
      speedIntervalReadings.clear();
      supplyCurrentIntervalReadings.clear();

      return String.format("%.2f", avgSpeed) + "," + String.format("%.2f", avgSupplyCurrent);
    }
    return null;
  }

  @Override
  public Pose3d getParentPosition() {
    if (loggableMechanism3dParent != null) {
      return loggableMechanism3dParent.getDisplayPose3d();
    }
    return new Pose3d();
  }

  @AutoLogOutput(key = "Pivotvator/Pivotvator Pivot/Display Pose3d")
  @Override
  public Pose3d getDisplayPose3d() {
    return getParentPosition()
        .plus(PivotvatorPivotConstants.BASE_TO_PIVOTVATOR_PIVOT_TRANSFORM)
        .plus(
            new Transform3d(
                new Translation3d(0, Units.inchesToMeters(getPosition()), 0), Rotation3d.kZero));
  }
}
