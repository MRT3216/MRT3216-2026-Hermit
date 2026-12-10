package frc.robot.constants;

import static edu.wpi.first.units.Units.DegreesPerSecond;
import static edu.wpi.first.units.Units.Feet;
import static edu.wpi.first.units.Units.Pounds;
import static edu.wpi.first.units.Units.Seconds;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.units.measure.Mass;
import edu.wpi.first.wpilibj.RobotBase;
import yams.motorcontrollers.SmartMotorControllerConfig.TelemetryVerbosity;

/** Robot-wide constants for Hermit. Subsystem-specific values live next to their subsystem. */
public final class Constants {
    private Constants() {}

    /**
     * Mode to use when not running on a real robot. Set to {@link Mode#REPLAY} to replay a log with
     * AdvantageKit. Note: the drive does not replay, because YAGSL owns the drive hardware (see
     * README).
     */
    public static final Mode simMode = Mode.SIM;

    /** Runtime mode, derived from whether we are on a real roboRIO. */
    public static Mode getMode() {
        return RobotBase.isReal() ? Mode.REAL : simMode;
    }

    public enum Mode {
        /** Running on a real robot. */
        REAL,
        /** Running a physics simulator. */
        SIM,
        /** Replaying from a log file. */
        REPLAY
    }

    /** Main control loop period (seconds). */
    public static final double loopPeriodSecs = 0.02;

    /** Watchdog period for loop overrun warnings (seconds). */
    public static final double loopPeriodWatchdogSecs = 0.2;

    /**
     * When true, YAMS publishes more telemetry (gains, currents). Leave false for normal driving:
     * HIGH telemetry on eight motors costs real loop time on a roboRIO.
     */
    public static boolean tuningMode = false;

    public static TelemetryVerbosity telemetryVerbosity() {
        return tuningMode ? TelemetryVerbosity.HIGH : TelemetryVerbosity.LOW;
    }

    /** Drivetrain constants that are not in the YAGSL JSON files. */
    public static final class DriveConstants {
        private DriveConstants() {}

        /** YAGSL config folder under src/main/deploy. */
        public static final String kSwerveConfigDir = "swerve/hermit";

        /**
         * Driving weight with bumpers and battery: the 2026 maximum; replace with the weighed value.
         */
        public static final Mass kRobotMass = Pounds.of(148);

        /** Top chassis speed used to scale joystick input (from the 2025 code). */
        public static final LinearVelocity kMaxLinearSpeed = Feet.per(Seconds).of(14.5);

        /** Top chassis turn rate used to scale joystick input. */
        public static final AngularVelocity kMaxAngularSpeed = DegreesPerSecond.of(540);

        /** Translation and heading PID used by YAMS for drive-to-pose and heading control. */
        public static final double kTranslationP = 4.0;

        public static final double kRotationP = 5.0;

        /** PathPlanner holonomic controller gains. */
        public static final double kPathTranslationP = 5.0;

        public static final double kPathRotationP = 5.0;
    }

    /** Driver controls. */
    public static final class OperatorConstants {
        private OperatorConstants() {}

        public static final int kDriverControllerPort = 0;
        public static final double kDeadband = 0.1;
        /** Fraction of top speed the left stick reaches at full deflection (2025 code used 0.8). */
        public static final double kTranslationScale = 0.8;
    }
}
