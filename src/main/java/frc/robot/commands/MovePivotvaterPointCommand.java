package frc.robot.commands;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc.robot.subsystems.elastic_updater.ElasticUpdater;
import frc.robot.subsystems.intake.IntakeController;
import frc.robot.subsystems.intake.IntakeController.IntakeState;
import frc.robot.subsystems.pivotvater.PivotvaterController;
import frc.robot.subsystems.shooter.ShooterController;
import frc.robot.subsystems.shooter.ShooterController.ShooterState;
import java.util.function.Supplier;

/**
 * Handles the shooting sequence while held. Toggles between spin-up and shoot states, runs
 * serializer intake, and cycles the intake up/down while shooting.
 *
 * <p>Use {@link #whileHeld()} for the whileTrue binding and {@link #onRelease()} for the onFalse
 * binding.
 */
public class MovePivotvaterPointCommand extends Command{
  
  private final PivotvaterController pivotvater;
  private double x;
  private double y;
  
  
  

  public MovePivotvaterPointCommand(
      PivotvaterController pivotvater) {
      this.pivotvater = pivotvater;
    
  }

  @Override
  public void initialize() {
    x = 0;
    y = 0;
  }
  @Override
  public void execute() {
    x = pivotvater.getX();
    y = pivotvater.getY();
    pivotvater.goToPoint(x, y);
  }
  

  
}
