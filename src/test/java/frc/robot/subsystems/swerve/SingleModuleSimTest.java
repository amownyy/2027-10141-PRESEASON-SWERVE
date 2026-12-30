package frc.robot.subsystems.swerve;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import swervelib.parser.SwerveParser;

/** Gerçek JSON ayarlarıyla tek modülü simülasyonda çalıştırır. */
class SingleModuleSimTest {

    private static SingleModuleSubsystem module;

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize(500, 0));
        module = new SingleModuleSubsystem();
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    @AfterEach
    void stop() {
        CommandScheduler.getInstance().cancelAll();
        runFor(module.goToAngle(0), 1.5);
        CommandScheduler.getInstance().cancelAll();
    }

    private static void runFor(Command command, double seconds) {
        CommandScheduler.getInstance().schedule(command);
        for (int i = 0; i < seconds / 0.02; i++) {
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            Timer.delay(0.02);
        }
    }

    private static void assertAngle(double expected, double tolerance) {
        double error = Math.IEEEremainder(module.getAngleDegrees() - expected, 360);
        assertEquals(0, error, tolerance, "açı " + module.getAngleDegrees());
    }

    @Test
    void createsOnlyTheSelectedModule() {
        assertEquals(1, SwerveParser.moduleJsons.length);
        assertEquals("frontleft", SmartDashboard.getString("Tek Modul/Modul", ""));
    }

    @Test
    void stickForwardDrivesForward() {
        runFor(module.driveWithStick(() -> 1, () -> 0), 2);
        assertAngle(0, 4);
        assertEquals(1.5, module.getSpeedMetersPerSecond(), 0.15);
    }

    @Test
    void stickDiagonalSteersAndDrives() {
        runFor(module.driveWithStick(() -> 0.7, () -> 0.7), 2);
        assertAngle(45, 4);
        assertTrue(module.getSpeedMetersPerSecond() > 1);
    }

    @Test
    void releasedStickHoldsAngleAndStops() {
        runFor(module.goToAngle(90), 1.5);
        runFor(module.driveWithStick(() -> 0.05, () -> 0), 1);
        assertAngle(90, 5);
        assertEquals(0, module.getSpeedMetersPerSecond(), 0.05);
    }

    @Test
    void buttonsGoToExactAngle() {
        runFor(module.goToAngle(-90), 2);
        assertAngle(-90, 4);
        runFor(module.goToAngle(180), 2);
        assertAngle(180, 4);
    }

    @Test
    void jogDriveSpinsForwardThenStops() {
        runFor(module.jogDrive(1.5), 1);
        assertTrue(module.getSpeedMetersPerSecond() > 0.2, "hız " + module.getSpeedMetersPerSecond());
        CommandScheduler.getInstance().cancelAll();
        runFor(module.driveWithStick(() -> 0, () -> 0), 1);
        assertEquals(0, module.getSpeedMetersPerSecond(), 0.05);
    }

    @Test
    void jogAzimuthTurnsCounterClockwise() {
        runFor(module.jogAzimuth(1.5), 0.3);
        assertTrue(module.getAngleDegrees() > 5, "açı " + module.getAngleDegrees());
    }

    @Test
    void dashboardPReachesTheMotor() {
        SmartDashboard.putNumber("Tek Modul/Ayar/Yonlendirme P", 0);
        runFor(module.goToAngle(90), 1);
        double withoutP = module.getAngleDegrees();
        SmartDashboard.putNumber("Tek Modul/Ayar/Yonlendirme P", 3.3);
        runFor(module.goToAngle(90), 1.5);
        assertEquals(0, withoutP, 10);
        assertAngle(90, 4);
    }

    @Test
    void directionResultExplainsTheProblem() {
        assertEquals("DOGRU", SingleModuleSubsystem.directionResult(40, 39));
        assertEquals("DOGRU", SingleModuleSubsystem.directionResult(-40, -41));
        assertTrue(SingleModuleSubsystem.directionResult(40, -39).startsWith("TERS"));
        assertTrue(SingleModuleSubsystem.directionResult(40, 0).contains("CANcoder"));
        assertTrue(SingleModuleSubsystem.directionResult(40, 60).contains("disli"));
    }
}
