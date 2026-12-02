package frc.robot.subsystems.swerve.controllers.translation;

public class PivotvaterTranslationController {
    Translation2d pastLinearVelocity;
    public void setPastLinearVelocity(Translation2d pastLinearVelocity) {
        this.pastLinearVelocity = pastLinearVelocity;
    }
}
