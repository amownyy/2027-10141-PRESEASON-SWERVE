package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.ModuleTestConstants;
import frc.robot.subsystems.swerve.SingleModuleSubsystem;

/** Tek modül testi: dört modüllü sürüş main branch'inde. */
public class RobotContainer {

    private final CommandXboxController driver =
            new CommandXboxController(ControllerConstants.DRIVER_CONTROLLER_PORT);
    private final SingleModuleSubsystem module = new SingleModuleSubsystem();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Xbox'ta ileri ve sol negatif gelir.
        module.setDefaultCommand(module.driveWithStick(() -> -driver.getLeftY(), () -> -driver.getLeftX()));

        // PID'siz yön testi: tuş basılı kaldığı sürece.
        driver.povUp().whileTrue(module.jogDrive(ModuleTestConstants.DRIVE_JOG_VOLTS));
        driver.povDown().whileTrue(module.jogDrive(-ModuleTestConstants.DRIVE_JOG_VOLTS));
        driver.povLeft().whileTrue(module.jogAzimuth(ModuleTestConstants.AZIMUTH_JOG_VOLTS));
        driver.povRight().whileTrue(module.jogAzimuth(-ModuleTestConstants.AZIMUTH_JOG_VOLTS));

        // Sabit açılar: tuşların yeri tekerin döneceği yönü gösterir.
        driver.y().whileTrue(module.goToAngle(0));
        driver.x().whileTrue(module.goToAngle(90));
        driver.a().whileTrue(module.goToAngle(180));
        driver.b().whileTrue(module.goToAngle(-90));
    }

    /** Tek modül testinde otonom yok. */
    public Command getAutonomousCommand() {
        return Commands.runOnce(() -> DriverStation.reportWarning("Tek modül testinde otonom yok.", false));
    }
}
