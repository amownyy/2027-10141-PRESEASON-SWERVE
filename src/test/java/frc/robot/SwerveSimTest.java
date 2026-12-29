package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.subsystems.swerve.SwerveSubsystem;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Gerçek JSON ayarlarını yükler ve simüle motorlarla sürer. Simülasyon gerçek zamanlı akar. */
class SwerveSimTest {

    private static SwerveSubsystem swerve;

    @BeforeAll
    static void setUp() {
        assertTrue(HAL.initialize(500, 0));
        swerve = new SwerveSubsystem();
    }

    @AfterEach
    void stop() {
        CommandScheduler.getInstance().cancelAll();
        swerve.driveRobotRelative(new ChassisSpeeds());
        run(0.5);
    }

    private static void enable(boolean test) {
        DriverStationSim.setDsAttached(true);
        DriverStationSim.setAutonomous(false);
        DriverStationSim.setTest(test);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
    }

    private static void run(double seconds) {
        for (int i = 0; i < seconds / 0.02; i++) {
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().run();
            Timer.delay(0.02);
        }
    }

    private static ChassisSpeeds driveFor(ChassisSpeeds speeds, double seconds) {
        CommandScheduler.getInstance().schedule(swerve.driveRobotRelative(() -> speeds, () -> 1.0));
        run(seconds);
        return swerve.getRobotRelativeSpeeds();
    }

    private static void assertSpeeds(ChassisSpeeds expected, ChassisSpeeds actual) {
        assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, 0.2, "vx " + actual);
        assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, 0.2, "vy " + actual);
        assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, 0.4, "omega " + actual);
    }

    @Test
    void drivesForward() {
        enable(false);
        ChassisSpeeds target = new ChassisSpeeds(2, 0, 0);
        assertSpeeds(target, driveFor(target, 2));
    }

    @Test
    void strafesLeft() {
        enable(false);
        ChassisSpeeds target = new ChassisSpeeds(0, 1.5, 0);
        assertSpeeds(target, driveFor(target, 2.5));
    }

    @Test
    void rotatesCounterClockwise() {
        enable(false);
        ChassisSpeeds target = new ChassisSpeeds(0, 0, 3);
        assertSpeeds(target, driveFor(target, 2.5));
    }

    @Test
    void impossibleRequestKeepsItsDirection() {
        enable(false);
        // İki eksende tavanın çok üstünde istek: yön 45 derece kalmalı, tekerler tavanı aşmamalı.
        ChassisSpeeds actual = driveFor(new ChassisSpeeds(6, 6, 0), 3);
        assertEquals(1.0, actual.vyMetersPerSecond / actual.vxMetersPerSecond, 0.1, actual.toString());
        for (SwerveModuleState state : swerve.getModuleStates()) {
            assertTrue(Math.abs(state.speedMetersPerSecond) < 5.5, state.toString());
        }
    }

    @Test
    void lockPointsWheelsAtCenter() {
        enable(false);
        CommandScheduler.getInstance().schedule(swerve.lock());
        run(2);
        double[] expected = {45, -45, -45, 45};
        SwerveModuleState[] states = swerve.getModuleStates();
        for (int i = 0; i < 4; i++) {
            double error = Math.IEEEremainder(states[i].angle.getDegrees() - expected[i], 180);
            assertEquals(0, error, 5, i + " " + states[i]);
        }
    }

    @Test
    void liveTuningCommandTurnsWheels() {
        enable(true);
        var tuning = NetworkTableInstance.getDefault().getTable("Tuning/swerve/modules");
        CommandScheduler.getInstance().schedule((Command) SmartDashboard.getData("Mechanisms/swerve/tuning"));
        tuning.getEntry("azimuth/angle").setDouble(30);
        tuning.getEntry("azimuth/enabled").setBoolean(true);
        run(2);
        double angle = swerve.getModuleStates()[0].angle.getDegrees();
        tuning.getEntry("azimuth/enabled").setBoolean(false);
        assertEquals(30, angle, 4);
    }

    @Test
    void sysIdDrivesWheelsStraight() {
        enable(true);
        CommandScheduler.getInstance()
                .schedule(swerve.sysIdDynamic(edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine.Direction.kForward));
        run(1.5);
        assertTrue(swerve.getRobotRelativeSpeeds().vxMetersPerSecond > 1, swerve.getRobotRelativeSpeeds().toString());
    }
}
