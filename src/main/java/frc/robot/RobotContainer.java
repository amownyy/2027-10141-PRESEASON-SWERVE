package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.SwerveConstants;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import yams.mechanisms.swerve.utility.SwerveInputStream;

public class RobotContainer {

    private final CommandXboxController driver =
            new CommandXboxController(ControllerConstants.DRIVER_CONTROLLER_PORT);
    private final SwerveSubsystem swerve = new SwerveSubsystem();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Xbox: ileri ve sol negatif gelir, WPILib'de ise +X ileri, +Y sol, +omega saat yönünün tersidir.
        SwerveInputStream driveInput = swerve.inputStream(
                        () -> -driver.getLeftY(),
                        () -> -driver.getLeftX(),
                        () -> -driver.getRightX())
                .withDeadband(ControllerConstants.JOYSTICK_DEADBAND)
                .withCubeTranslationControllerAxis()
                .withCubeRotationControllerAxis();

        swerve.setDefaultCommand(swerve.driveRobotRelative(
                driveInput,
                () -> driver.rightBumper().getAsBoolean() ? SwerveConstants.SLOW_MODE_MULTIPLIER : 1.0));

        Trigger test = RobotModeTriggers.test();

        // Normal sürüş
        driver.x().and(test.negate()).whileTrue(swerve.lock());

        // SysId: yalnızca Test modunda, tuş BASILI tutulduğu sürece çalışır.
        driver.start().and(driver.y()).and(test).whileTrue(swerve.sysIdQuasistatic(Direction.kForward));
        driver.start().and(driver.x()).and(test).whileTrue(swerve.sysIdQuasistatic(Direction.kReverse));
        driver.back().and(driver.y()).and(test).whileTrue(swerve.sysIdDynamic(Direction.kForward));
        driver.back().and(driver.x()).and(test).whileTrue(swerve.sysIdDynamic(Direction.kReverse));
    }

    /** Henüz otonom yok: robot otonomda hareket etmez. */
    public Command getAutonomousCommand() {
        return Commands.runOnce(() -> DriverStation.reportWarning("Otonom tanımlı değil.", false));
    }
}
