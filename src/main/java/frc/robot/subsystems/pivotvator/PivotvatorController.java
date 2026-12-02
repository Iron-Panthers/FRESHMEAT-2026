package frc.robot.subsystems.pivotvator;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.lib.generic_subsystems.superstructure.GenericSuperstructure.ControlMode;
import frc.robot.subsystems.pivotvator.pivotvator_elevator.PivotvatorElevator;
import frc.robot.subsystems.pivotvator.pivotvator_elevator.PivotvatorElevatorConstants;
import frc.robot.subsystems.pivotvator.pivotvator_elevator.PivotvatorElevator.PivotvatorElevatorTarget;
import frc.robot.subsystems.pivotvator.pivotvator_elevator.PivotvatorElevatorConstants;
import frc.robot.subsystems.pivotvator.pivotvator_pivot.PivotvatorPivot;
import frc.robot.subsystems.pivotvator.pivotvator_pivot.PivotvatorPivot.PivotvatorPivotTarget;


import org.littletonrobotics.junction.Logger;

public class PivotvatorController extends SubsystemBase {

  public enum PivotvatorState {
    IDLE(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.NONE),
    STOW(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.NONE),
    LOW(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.LOW),
    MID(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.CENTER_POINT),
    HIGH(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.FULL_EXTEND),
    MANUAL(null,null), //hope this works 
    ZEROING(PivotvatorPivotTarget.STOW, PivotvatorElevatorTarget.NONE),
    TEST_45(PivotvatorPivotTarget.TEST_45, PivotvatorElevatorTarget.NONE),
    TEST_90(PivotvatorPivotTarget.TEST_90, PivotvatorElevatorTarget.NONE),
    TEST_135(PivotvatorPivotTarget.TEST_135, PivotvatorElevatorTarget.NONE),
    TEST_180(PivotvatorPivotTarget.TEST_180, PivotvatorElevatorTarget.NONE),
    TEST_225(PivotvatorPivotTarget.TEST_225, PivotvatorElevatorTarget.NONE),
    TEST_270(PivotvatorPivotTarget.TEST_270, PivotvatorElevatorTarget.NONE),
    TEST_315(PivotvatorPivotTarget.TEST_315, PivotvatorElevatorTarget.NONE),
    TEST_360(PivotvatorPivotTarget.TEST_360, PivotvatorElevatorTarget.NONE);

    private PivotvatorPivotTarget pivotTarget;
    private PivotvatorElevatorTarget elevatorTarget;

    private PivotvatorState(
        PivotvatorPivotTarget pivotTarget, PivotvatorElevatorTarget elevatorTarget) {
      this.pivotTarget = pivotTarget;
      this.elevatorTarget = elevatorTarget;
    }

    public PivotvatorPivotTarget getPivotTarget() {
      return pivotTarget;
    }

    public PivotvatorElevatorTarget getElevatorTarget() {
      return elevatorTarget;
    }
  }

  private final PivotvatorPivot pivot;
  private final PivotvatorElevator elevator; 
  

  private PivotvatorState targetState = PivotvatorState.IDLE;
  private boolean stopped = false;

  private double position;
  private double totalOffset;
  private double x = 0;
  private double y = 0;
  private double xAxis;
  private double yAxis;
  private final double PIVOTVATOR_MANUAL_INCHES_PER_SECOND  = 1;

  public PivotvatorController(PivotvatorPivot pivot, PivotvatorElevator elevator) {
    this.pivot = pivot;
    this.elevator = elevator;
  }

  @Override
  public void periodic() {
    Logger.recordOutput("Pivotvator/State", targetState);

    //setTargetState(PivotvatorState.HIGH); //Why is this here?
    x += (xAxis/(PivotvatorElevatorConstants.BASE_HEIGHT + PivotvatorElevatorConstants.ARM_LENGTH)) * PIVOTVATOR_MANUAL_INCHES_PER_SECOND;
    y += (yAxis/(PivotvatorElevatorConstants.BASE_HEIGHT + PivotvatorElevatorConstants.ARM_LENGTH)) * PIVOTVATOR_MANUAL_INCHES_PER_SECOND;
    if (stopped) {
      pivot.setControlMode(ControlMode.STOP);
      elevator.setControlMode(ControlMode.STOP);
    } else if (targetState == PivotvatorState.MANUAL) {
      goToPoint(x, y);
    } else {
      pivot.setPositionTarget(targetState.getPivotTarget());
      elevator.setPositionTarget(targetState.getElevatorTarget());
    }

    pivot.periodic();
    elevator.periodic();
    
    position = elevator.getPosition() - totalOffset;
    totalOffset = pivot.getPosition() * PivotvatorElevatorConstants.ELEVATOR_PIVOT_GEAR_RATIO; 
    position += totalOffset;
    
    elevator.setPositionOffset(position);

    Logger.recordOutput("Pivotvator/Reached", reachedTarget());
  }

  public void setTargetState(PivotvatorState targetState) {
    setStopped(false);
    this.targetState = targetState;
  }

  public void setStopped(boolean stopped) {
    this.stopped = stopped;
  }

  public boolean reachedTarget() {
    return pivot.reachedTarget() && elevator.reachedTarget();
  }

  public Command setTargetStateCommand(PivotvatorState targetState) {
    return new InstantCommand(() -> setTargetState(targetState), this)
        .andThen(new WaitCommand(0.2).andThen(new WaitUntilCommand(this::reachedTarget)));
  }

  public Command setStoppedCommand(boolean stopped) {
    return new InstantCommand(() -> setStopped(stopped));
  }

  public Command zeroCommand() {
    return new InstantCommand(
        () -> {
          setTargetState(PivotvatorState.ZEROING);
          pivot.setControlMode(ControlMode.ZEROING);
          elevator.setControlMode(ControlMode.ZEROING);
        },
        this);
  }
  public void goToPoint(double x, double y) {
    double unitLength = Math.sqrt(x*x+y*y);
    double unitRotations = Math.atan2(y, x);
    double length = unitLength * (PivotvatorElevatorConstants.BASE_HEIGHT + PivotvatorElevatorConstants.ARM_LENGTH);
    double rotations = unitRotations/(2*Math.PI);
    if(length > PivotvatorElevatorConstants.BASE_HEIGHT  && unitLength < 1 && rotations < 0.5 && rotations > 0 ) {
    elevator.setPositionTargetManual(length, elevator.getSupplyCurrentAmps());
    pivot.setPositionTargetManual(rotations, pivot.getSupplyCurrentAmps() );
    }
  }

  public Command testCommand() {
    return testElevatorCommand().andThen(testPivotCommand()).withName("PV cmd");
  }

  public Command testElevatorCommand() {
    return testStepCommand(PivotvatorState.HIGH)
        .andThen(testStepCommand(PivotvatorState.MID))
        .andThen(testStepCommand(PivotvatorState.STOW))
        .withName("PVE test");
  }

  public Command testPivotCommand() {
    return testStepCommand(PivotvatorState.TEST_45)
        .andThen(testStepCommand(PivotvatorState.TEST_90))
        .andThen(testStepCommand(PivotvatorState.TEST_135))
        .andThen(testStepCommand(PivotvatorState.TEST_180))
        .andThen(testStepCommand(PivotvatorState.TEST_225))
        .andThen(testStepCommand(PivotvatorState.TEST_270))
        .andThen(testStepCommand(PivotvatorState.TEST_315))
        .andThen(testStepCommand(PivotvatorState.TEST_360))
        .andThen(testStepCommand(PivotvatorState.STOW))
        .withName("PPV test");
  }

  private Command testStepCommand(PivotvatorState state) {
    return setTargetStateCommand(state);
        // .withTimeout(TEST_STEP_TIMEOUT_SECONDS)
        // .andThen(new WaitCommand(TEST_STEP_PAUSE_SECONDS));
  }

  public void stopZeroing() {
    pivot.endZeroing();
    elevator.endZeroing();
  }
  public double getY() {
    return y;
  }
  public double getX() {
    return x;
  }
  public void movePointController(double xAxis, double yAxis) {
    if(targetState != PivotvatorState.MANUAL) {
      targetState = PivotvatorState.MANUAL;
    }
    this.xAxis = xAxis;
    this.yAxis = yAxis;
    

  }

}
