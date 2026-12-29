package frc.robot;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;

public final class Constants {

    public static final class SwerveConstants {
        /** src/main/deploy altındaki YAGSL ayar klasörü. */
        public static final String CONFIG_DIRECTORY = "swerve";
        /** NetworkTables adı: Mechanisms/swerve ve Tuning/swerve. */
        public static final String TELEMETRY_NAME = "swerve";

        // MK5i R2 (6.03:1), Kraken X60 ve 4" teker ile teorik tavan ~5.3 m/s.
        public static final LinearVelocity MAX_LINEAR_SPEED = MetersPerSecond.of(4.5);
        public static final AngularVelocity MAX_ANGULAR_SPEED = RotationsPerSecond.of(1.25);

        /** Sağ bumper basılıyken uygulanan hız çarpanı. */
        public static final double SLOW_MODE_MULTIPLIER = 0.3;
    }

    public static final class ControllerConstants {
        public static final int DRIVER_CONTROLLER_PORT = 0;
        public static final double JOYSTICK_DEADBAND = 0.08;
    }
}
