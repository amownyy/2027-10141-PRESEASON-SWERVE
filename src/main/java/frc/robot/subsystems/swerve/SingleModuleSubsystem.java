package frc.robot.subsystems.swerve;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.Volts;

import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.ModuleTestConstants;
import frc.robot.Constants.SwerveConstants;
import java.io.File;
import java.util.Arrays;
import java.util.function.DoubleSupplier;
import swervelib.parser.SwerveParser;
import swervelib.parser.json.ModuleJson;
import yams.mechanisms.config.SwerveDriveConfig;
import yams.mechanisms.swerve.SwerveModule;
import yams.motorcontrollers.SmartMotorController;
import yams.motorcontrollers.SmartMotorControllerConfig.MotorMode;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

/**
 * Yalnızca bir modülü çalıştırır, diğer üçünün CAN ID'lerine hiç dokunmaz. Modül tam robotla aynı
 * JSON dosyalarından kurulur, burada bulunan offset ve PID değerleri orada da geçerlidir.
 */
public class SingleModuleSubsystem extends SubsystemBase {

    private static final String TABLE = "Tek Modul/";
    private static final double RESEED_PERIOD_SECONDS = 1.0;
    /** Yön testi, motor teker açısını bu kadar çevirdikten sonra karar verir. */
    private static final double DIRECTION_CHECK_DEGREES = 30;

    private final SwerveModule module;
    private final SmartMotorController driveMotor;
    private final SmartMotorController azimuthMotor;
    private final CANcoder cancoder;
    private final Timer reseedTimer = new Timer();

    private double azimuthP;
    private double azimuthD;
    private double driveP;

    private Rotation2d targetAngle = Rotation2d.kZero;

    private double lastMotorDegrees;
    private double lastCancoderDegrees;
    private double motorTravelDegrees;
    private double cancoderTravelDegrees;

    public SingleModuleSubsystem() {
        SwerveParser.parse(new File(Filesystem.getDeployDirectory(), SwerveConstants.CONFIG_DIRECTORY));
        ModuleJson json = keepOnly(ModuleTestConstants.MODULE + ".json");

        module = createModule();
        driveMotor = module.getDriveMotorController();
        azimuthMotor = module.getAzimuthMotorController();
        driveMotor.setIdleMode(MotorMode.BRAKE);
        module.setupTelemetry(SwerveConstants.TELEMETRY_NAME);

        // Yalnızca bağlantı durumunu okumak için: YAGSL kendi CANcoder nesnesini dışarı vermiyor.
        cancoder = new CANcoder(json.absoluteEncoder.id);

        azimuthP = SwerveParser.pidfPropertiesJson.angle.p;
        azimuthD = SwerveParser.pidfPropertiesJson.angle.d;
        driveP = SwerveParser.pidfPropertiesJson.drive.p;
        SmartDashboard.putNumber(TABLE + "Ayar/Yonlendirme P", azimuthP);
        SmartDashboard.putNumber(TABLE + "Ayar/Yonlendirme D", azimuthD);
        SmartDashboard.putNumber(TABLE + "Ayar/Surus P", driveP);
        SmartDashboard.putString(TABLE + "Modul", module.getName());
        SmartDashboard.putString(TABLE + "Yon Testi", "Yapilmadi: D-pad sola basili tut");

        reseedTimer.start();
    }

    /** Okunan ayarlardan diğer modülleri çıkarır ki YAGSL onların motorlarını hiç oluşturmasın. */
    private static ModuleJson keepOnly(String fileName) {
        int index = Arrays.asList(SwerveParser.swerveDriveJson.modules).indexOf(fileName);
        if (index < 0) {
            throw new IllegalArgumentException("ModuleTestConstants.MODULE hatalı, dosya yok: " + fileName);
        }
        ModuleJson json = SwerveParser.moduleJsons[index];
        SwerveParser.swerveDriveJson.modules = new String[] {fileName};
        SwerveParser.moduleJsons = new ModuleJson[] {json};
        return json;
    }

    /**
     * YAGSL modülü kurup config'e koyar, ardından SwerveDrive oluşturur. SwerveDrive en az iki modül
     * istediği için o son adım tek modülde her zaman hata verir. Modül o ana kadar hazır olduğundan
     * config'ten alınır. Modül kurulamadıysa hata gizlenmez.
     */
    private SwerveModule createModule() {
        SwerveDriveConfig config = new SwerveDriveConfig()
                .withSubsystem(this)
                .withTelemetry(SwerveConstants.TELEMETRY_NAME, TelemetryVerbosity.HIGH);
        try {
            SwerveParser.createSwerveDrive(config);
        } catch (IllegalArgumentException e) {
            if (config.getModules() == null || config.getModules().length != 1) {
                throw e;
            }
        }
        return config.getModules()[0];
    }

    @Override
    public void periodic() {
        module.updateTelemetry();
        applyTuning();

        if (DriverStation.isDisabled() && reseedTimer.advanceIfElapsed(RESEED_PERIOD_SECONDS)) {
            module.seedAzimuthEncoder();
        }

        double actual = getAngleDegrees();
        SmartDashboard.putNumber(TABLE + "Aci Hedef", targetAngle.getDegrees());
        SmartDashboard.putNumber(TABLE + "Aci Gercek", actual);
        SmartDashboard.putNumber(TABLE + "Aci Hata", wrap(targetAngle.getDegrees() - actual));
        SmartDashboard.putNumber(TABLE + "Hiz Gercek", getSpeedMetersPerSecond());
        SmartDashboard.putNumber(
                TABLE + "Offset", MathUtil.inputModulus(module.getRawAbsoluteEncoderAngle().in(Degrees), 0, 360));

        SmartDashboard.putBoolean(TABLE + "Bagli/Kraken", ((TalonFX) driveMotor.getMotorController()).isConnected());
        SmartDashboard.putBoolean(TABLE + "Bagli/CANcoder", cancoder.isConnected());
        SmartDashboard.putBoolean(TABLE + "Bagli/SPARK MAX", isSparkConnected());
    }

    @Override
    public void simulationPeriodic() {
        module.simIterate();
    }

    private boolean isSparkConnected() {
        SparkMax spark = (SparkMax) azimuthMotor.getMotorController();
        return spark.getBusVoltage() > 1 && spark.getLastError() == REVLibError.kOk;
    }

    /** Dashboard'da değişen PID değerlerini anında motora yollar. Kalıcı değildir. */
    private void applyTuning() {
        double newAzimuthP = SmartDashboard.getNumber(TABLE + "Ayar/Yonlendirme P", azimuthP);
        double newAzimuthD = SmartDashboard.getNumber(TABLE + "Ayar/Yonlendirme D", azimuthD);
        double newDriveP = SmartDashboard.getNumber(TABLE + "Ayar/Surus P", driveP);
        if (newAzimuthP != azimuthP) {
            azimuthP = newAzimuthP;
            azimuthMotor.setKp(azimuthP);
        }
        if (newAzimuthD != azimuthD) {
            azimuthD = newAzimuthD;
            azimuthMotor.setKd(azimuthD);
        }
        if (newDriveP != driveP) {
            driveP = newDriveP;
            driveMotor.setKp(driveP);
        }
    }

    // ---------------------------------------------------------------- Komutlar

    /** Teker çubuğun gösterdiği yöne döner ve itildiği kadar hızlanır. Çubuk bırakılınca açıyı korur. */
    public Command driveWithStick(DoubleSupplier forward, DoubleSupplier left) {
        return startRun(this::holdCurrentAngle, () -> {
                    double x = forward.getAsDouble();
                    double y = left.getAsDouble();
                    double amount = MathUtil.applyDeadband(
                            Math.min(1, Math.hypot(x, y)), ControllerConstants.JOYSTICK_DEADBAND);
                    if (amount > 0) {
                        targetAngle = new Rotation2d(x, y);
                    }
                    module.setSwerveModuleState(new SwerveModuleState(
                            amount * ModuleTestConstants.MAX_SPEED_METERS_PER_SECOND, targetAngle));
                })
                .withName("Cubukla Sur");
    }

    /** Sürüş durur, teker tam bu açıya gider (kısa yol için ters çevirme yapılmaz). P ayarı için. */
    public Command goToAngle(double degrees) {
        return run(() -> {
                    targetAngle = Rotation2d.fromDegrees(degrees);
                    driveMotor.setVelocity(MetersPerSecond.zero());
                    azimuthMotor.setPosition(targetAngle.getMeasure());
                })
                .withName("Aciya Git " + degrees);
    }

    /** PID olmadan yalnızca sürüş motoruna voltaj verir. */
    public Command jogDrive(double volts) {
        return startRun(this::holdCurrentAngle, () -> driveMotor.setVoltage(Volts.of(volts)))
                .finallyDo(this::stop)
                .withName("Surus Yon Testi");
    }

    /** PID olmadan yalnızca yönlendirme motoruna voltaj verir, motor ile CANcoder yönünü karşılaştırır. */
    public Command jogAzimuth(double volts) {
        return startRun(this::startDirectionCheck, () -> {
                    azimuthMotor.setVoltage(Volts.of(volts));
                    updateDirectionCheck();
                })
                .finallyDo(this::stop)
                .withName("Yonlendirme Yon Testi");
    }

    private void holdCurrentAngle() {
        targetAngle = Rotation2d.fromDegrees(getAngleDegrees());
    }

    private void stop() {
        driveMotor.setVoltage(Volts.zero());
        azimuthMotor.setVoltage(Volts.zero());
        holdCurrentAngle();
    }

    // ---------------------------------------------------------------- Yön testi

    private void startDirectionCheck() {
        driveMotor.setVoltage(Volts.zero());
        lastMotorDegrees = azimuthMotor.getMechanismPosition().in(Degrees);
        lastCancoderDegrees = module.getRawAbsoluteEncoderAngle().in(Degrees);
        motorTravelDegrees = 0;
        cancoderTravelDegrees = 0;
        SmartDashboard.putString(TABLE + "Yon Testi", "Olculuyor");
    }

    private void updateDirectionCheck() {
        double motorDegrees = azimuthMotor.getMechanismPosition().in(Degrees);
        double cancoderDegrees = module.getRawAbsoluteEncoderAngle().in(Degrees);
        motorTravelDegrees += wrap(motorDegrees - lastMotorDegrees);
        cancoderTravelDegrees += wrap(cancoderDegrees - lastCancoderDegrees);
        lastMotorDegrees = motorDegrees;
        lastCancoderDegrees = cancoderDegrees;
        if (Math.abs(motorTravelDegrees) >= DIRECTION_CHECK_DEGREES) {
            SmartDashboard.putString(
                    TABLE + "Yon Testi", directionResult(motorTravelDegrees, cancoderTravelDegrees));
        }
    }

    /** Motorun ve CANcoder'ın aynı sürede döndüğü açıları karşılaştırır. */
    static String directionResult(double motorDegrees, double cancoderDegrees) {
        double ratio = cancoderDegrees / motorDegrees;
        if (Math.abs(ratio) < 0.2) {
            return "HATA: motor donuyor ama CANcoder degismiyor";
        }
        if (ratio < 0) {
            return "TERS: inverted.angle degerini degistir";
        }
        if (ratio < 0.8 || ratio > 1.25) {
            return "HATA: yon dogru ama disli orani tutmuyor";
        }
        return "DOGRU";
    }

    // ---------------------------------------------------------------- Durum

    /** Tekerin açısı, -180..180 derece, saat yönünün tersi pozitif. */
    public double getAngleDegrees() {
        return wrap(azimuthMotor.getMechanismPosition().in(Degrees));
    }

    public double getSpeedMetersPerSecond() {
        return driveMotor.getMeasurementVelocity().in(MetersPerSecond);
    }

    private static double wrap(double degrees) {
        return MathUtil.inputModulus(degrees, -180, 180);
    }
}
