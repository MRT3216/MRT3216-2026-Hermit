package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.junit.jupiter.api.Assertions.fail;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import yams.mechanisms.config.SwerveDriveConfig;

/**
 * {@link HeadingSource} with a fake navX and wheels, read through the settings {@link Drive} gives
 * the swerve library. It builds no {@link Drive}: only one can exist per JVM (see {@code
 * RobotContainerTest}), and in simulation the library ignores its gyro input anyway.
 */
class HeadingSourceTest {
    private static final double kLoop = 0.02;
    private static final double kTolDeg = 1e-3;

    private boolean navxUsable;
    private double navxDeg;
    private double wheelOmega;
    private double nowSec;

    @BeforeAll
    static void startHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @BeforeEach
    void reset() {
        navxUsable = true;
        navxDeg = 0.0;
        wheelOmega = 0.0;
        nowSec = 100.0;
    }

    private HeadingSource newSource() {
        return new HeadingSource(
                () -> navxUsable, () -> Rotation2d.fromDegrees(navxDeg), () -> wheelOmega);
    }

    private void runOneSecond(HeadingSource source) {
        for (int i = 0; i < 50; i++) {
            source.update(nowSec += kLoop);
        }
    }

    @Test
    void aNavXAtANonZeroAngleAtConstructionDoesNotTurnThePose() {
        navxDeg = 37.0;
        HeadingSource source = newSource();
        SwerveDriveConfig config = Drive.swerveConfig(source);
        assertEquals(37.0, config.getGyroAngle().in(Degrees), kTolDeg);

        // The pose estimator the way the swerve library builds it: from the gyro at construction.
        SwerveModulePosition[] still = {
            new SwerveModulePosition(), new SwerveModulePosition(),
            new SwerveModulePosition(), new SwerveModulePosition()
        };
        SwerveDrivePoseEstimator pose =
                new SwerveDrivePoseEstimator(
                        new SwerveDriveKinematics(
                                new Translation2d(0.3, 0.3),
                                new Translation2d(0.3, -0.3),
                                new Translation2d(-0.3, 0.3),
                                new Translation2d(-0.3, -0.3)),
                        new Rotation2d(config.getGyroAngle()),
                        still,
                        config.getInitialPose());

        source.update(nowSec); // the first periodic
        assertTrue(source.usingGyro());
        Pose2d first = pose.update(new Rotation2d(config.getGyroAngle()), still);
        assertEquals(0.0, first.getRotation().getDegrees(), kTolDeg);

        navxDeg = 47.0; // and a real turn still counts
        source.update(nowSec += kLoop);
        Pose2d turned = pose.update(new Rotation2d(config.getGyroAngle()), still);
        assertEquals(10.0, turned.getRotation().getDegrees(), kTolDeg);
    }

    @Test
    void aNavXUnusableAtConstructionDoesNotJumpWhenItBecomesUsable() {
        navxUsable = false;
        navxDeg = 37.0;
        HeadingSource source = newSource();
        assertFalse(source.usingGyro());
        double atConstruction = source.gyroAngle().in(Degrees);

        // Calibration finishes before the first loop.
        navxUsable = true;
        source.update(nowSec);
        assertEquals(atConstruction, source.gyroAngle().in(Degrees), kTolDeg);
        runOneSecond(source);
        assertTrue(source.usingGyro());
        assertEquals(atConstruction, source.gyroAngle().in(Degrees), kTolDeg);
    }

    @Test
    void constructionDoesNotReadTheWheels() {
        // In Drive the modules do not exist yet at this point, so reading them would crash.
        new HeadingSource(() -> false, () -> Rotation2d.kZero, () -> fail("read the wheels"));
    }

    @Test
    void theSwerveLibrarysGyroInputFollowsTheWheelsWhenTheNavXDrops() {
        HeadingSource source = newSource();
        SwerveDriveConfig config = Drive.swerveConfig(source);
        source.update(nowSec); // the first loop only stamps the time

        navxUsable = false;
        wheelOmega = Math.PI / 2;
        runOneSecond(source);

        assertFalse(source.usingGyro());
        assertEquals(90.0, config.getGyroAngle().in(Degrees), kTolDeg);
    }
}
