package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Rotations;
import static edu.wpi.first.units.Units.Second;
import static edu.wpi.first.units.Units.Seconds;
import static edu.wpi.first.units.Units.Volts;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.Constants.SwerveConstants;
import java.io.File;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import swervelib.parser.SwerveParser;
import yams.mechanisms.config.SwerveDriveConfig;
import yams.mechanisms.swerve.SwerveDrive;
import yams.mechanisms.swerve.SwerveModule;
import yams.mechanisms.swerve.utility.SwerveInputStream;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

/** MK5i swerve: Kraken X60 sürüş, SPARK MAX + NEO 2.0 yönlendirme, CANcoder. Ayarlar deploy/swerve içinde. */
public class SwerveSubsystem extends SubsystemBase {

    private static final double RESEED_PERIOD_SECONDS = 1.0;

    private final SwerveDrive drive;
    private final SysIdRoutine driveSysId;
    private final Timer reseedTimer = new Timer();

    public SwerveSubsystem() {
        SwerveDriveConfig config = new SwerveDriveConfig()
                .withSubsystem(this)
                .withStartingPose(Pose2d.kZero)
                .withMaximumChassisSpeed(SwerveConstants.MAX_LINEAR_SPEED, SwerveConstants.MAX_ANGULAR_SPEED)
                // Canlı tuning komutu, kullanılmasalar bile bu iki kontrolcüyü ister.
                .withTranslationController(new PIDController(4, 0, 0))
                .withRotationController(new PIDController(3, 0, 0))
                // Canlı tuning yalnızca HIGH seviyesinde yayınlanır.
                .withTelemetry(SwerveConstants.TELEMETRY_NAME, TelemetryVerbosity.HIGH);

        SwerveParser.parse(new File(Filesystem.getDeployDirectory(), SwerveConstants.CONFIG_DIRECTORY));

        // Gyro yok: swervedrive.json'da "custom" yazıyor, yön hep 0 kabul edilir. Bu yüzden sürüş robota
        // göredir ve getPose() robot döndükten sonra güvenilmezdir.
        config.withGyro(Rotations::zero);

        drive = SwerveParser.createSwerveDrive(config);

        // YAGSL sürüş motorlarını coast'ta bırakır, robot disable olunca kaymasın.
        for (SwerveModule module : drive.getModules()) {
            module.getDriveMotorController().setIdleMode(MotorMode.BRAKE);
        }

        driveSysId = new SysIdRoutine(
                new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(4), Seconds.of(6)),
                new SysIdRoutine.Mechanism(this::applyDriveVoltage, this::logDriveMotors, this, "swerve-drive"));

        reseedTimer.start();
    }

    @Override
    public void periodic() {
        drive.updateTelemetry();

        for (SwerveModule module : drive.getModules()) {
            double rawDegrees = module.getRawAbsoluteEncoderAngle().in(Degrees);
            SmartDashboard.putNumber("Swerve Offset/" + module.getName(), wrapDegrees(rawDegrees));
        }

        // SPARK MAX açıyı kendi encoder'ından tutar. Açılışta CANcoder henüz hazır değilse yanlış
        // başlamasın diye, robot disable iken CANcoder'dan tekrar eşitle.
        if (DriverStation.isDisabled() && reseedTimer.advanceIfElapsed(RESEED_PERIOD_SECONDS)) {
            for (SwerveModule module : drive.getModules()) {
                module.seedAzimuthEncoder();
            }
        }
    }

    @Override
    public void simulationPeriodic() {
        drive.simIterate();
    }

    // ---------------------------------------------------------------- Sürüş

    /** Eksenler -1..1 aralığında: x ileri, y sol, omega saat yönünün tersi pozitif. */
    public SwerveInputStream inputStream(DoubleSupplier x, DoubleSupplier y, DoubleSupplier omega) {
        return new SwerveInputStream(drive, x, y, omega);
    }

    /**
     * Robota göre sürüş: çubuk ileri = robotun önü. Test modunda bilerek hiçbir şey yapmaz, yoksa
     * canlı tuning komutuyla aynı motorlara yazıp çakışır.
     */
    public Command driveRobotRelative(Supplier<ChassisSpeeds> speeds, DoubleSupplier multiplier) {
        return run(() -> {
            if (!DriverStation.isTest()) {
                driveRobotRelative(speeds.get().times(multiplier.getAsDouble()));
            }
        }).withName("Drive Robot Relative");
    }

    public void driveRobotRelative(ChassisSpeeds speeds) {
        drive.setRobotRelativeChassisSpeeds(limitToModuleSpeed(speeds));
    }

    /** Tekerleri X yapar, robot itilmeye direnir. */
    public Command lock() {
        return run(drive::lockPose).withName("X Lock");
    }

    /**
     * YAMS 2026.9.16 teker hızlarını sınırlamaz. Bir teker tavanı aşacaksa bütün hareketi aynı
     * oranda küçült ki robot istenen yönde gitmeye devam etsin.
     */
    private ChassisSpeeds limitToModuleSpeed(ChassisSpeeds speeds) {
        double maxModuleSpeed =
                drive.getConfig().getMaximumModuleLinearVelocity().orElseThrow().in(MetersPerSecond);
        double fastest = 0;
        for (SwerveModuleState state : drive.getKinematics().toSwerveModuleStates(speeds)) {
            fastest = Math.max(fastest, Math.abs(state.speedMetersPerSecond));
        }
        return fastest > maxModuleSpeed ? speeds.times(maxModuleSpeed / fastest) : speeds;
    }

    // ---------------------------------------------------------------- Durum

    public Pose2d getPose() {
        return drive.getPose();
    }

    public ChassisSpeeds getRobotRelativeSpeeds() {
        return drive.getRobotRelativeSpeed();
    }

    public SwerveModuleState[] getModuleStates() {
        return drive.getModuleStates();
    }

    private static double wrapDegrees(double degrees) {
        return ((degrees % 360) + 360) % 360;
    }

    // ---------------------------------------------------------------- SysId (sürüş kS, kV, kA)

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return driveSysId.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return driveSysId.dynamic(direction);
    }

    /** Tekerleri düz tutup dört sürüş motoruna aynı voltajı verir. */
    private void applyDriveVoltage(Voltage voltage) {
        for (SwerveModule module : drive.getModules()) {
            module.getAzimuthMotorController().setPosition(Rotations.zero());
            module.getDriveMotorController().setVoltage(voltage);
        }
    }

    /** Teker turu cinsinden kaydeder: pidfproperties.json'daki s/v/a ile aynı birim. */
    private void logDriveMotors(SysIdRoutineLog log) {
        for (SwerveModule module : drive.getModules()) {
            var motor = module.getDriveMotorController();
            log.motor(module.getName())
                    .voltage(motor.getVoltage())
                    .angularPosition(motor.getMechanismPosition())
                    .angularVelocity(motor.getMechanismVelocity());
        }
    }
}
