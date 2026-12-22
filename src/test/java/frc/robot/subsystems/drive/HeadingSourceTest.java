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
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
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

    private final SwerveDriveKinematics kinematics =
            new SwerveDriveKinematics(
                    new Translation2d(0.3, 0.3),
                    new Translation2d(0.3, -0.3),
                    new Translation2d(-0.3, 0.3),
                    new Translation2d(-0.3, -0.3));

    /** What the navX driver says. After the data stops it can still say it is ready. */
    private boolean navxReady;

    private boolean navxSending;
    private int navxCount;
    private double navxDeg;

    /** How far the robot has really turned; the wheels always see it. */
    private double robotDeg;

    private double nowSec;

    @BeforeAll
    static void startHal() {
        assertTrue(HAL.initialize(500, 0));
    }

    @BeforeEach
    void reset() {
        navxReady = true;
        navxSending = true;
        navxCount = 1;
        navxDeg = 0.0;
        robotDeg = 0.0;
        nowSec = 100.0;
    }

    private HeadingSource newSource() {
        return new HeadingSource(
                () -> navxReady,
                () -> navxCount,
                () -> Rotation2d.fromDegrees(navxDeg),
                () -> kinematics,
                this::wheels);
    }

    /** Wheel positions after spinning in place to {@link #robotDeg}. */
    private SwerveModulePosition[] wheels() {
        SwerveModuleState[] spin =
                kinematics.toSwerveModuleStates(new ChassisSpeeds(0.0, 0.0, Math.toRadians(1.0)));
        SwerveModulePosition[] positions = new SwerveModulePosition[spin.length];
        for (int i = 0; i < spin.length; i++) {
            positions[i] =
                    new SwerveModulePosition(spin[i].speedMetersPerSecond * robotDeg, spin[i].angle);
        }
        return positions;
    }

    /** One loop: the robot turns, and the navX sees it if it is sending. */
    private void step(HeadingSource source, double turnDeg, double dt) {
        nowSec += dt;
        robotDeg += turnDeg;
        if (navxSending) {
            navxDeg += turnDeg;
            navxCount++;
        }
        source.update(nowSec);
    }

    private void run(HeadingSource source, int loops, double turnDegPerLoop) {
        for (int i = 0; i < loops; i++) {
            step(source, turnDegPerLoop, kLoop);
        }
    }

    private static double degrees(HeadingSource source) {
        return source.gyroAngle().in(Degrees);
    }

    @Test
    void aNavXAtANonZeroAngleAtConstructionDoesNotTurnThePose() {
        navxDeg = 37.0;
        HeadingSource source = newSource();
        SwerveDriveConfig config = Drive.swerveConfig(source);
        assertEquals(37.0, config.getGyroAngle().in(Degrees), kTolDeg);

        // The pose estimator the way the swerve library builds it: from the gyro at construction.
        SwerveDrivePoseEstimator pose =
                new SwerveDrivePoseEstimator(
                        kinematics, new Rotation2d(config.getGyroAngle()), wheels(), config.getInitialPose());

        source.update(nowSec); // the first periodic
        assertTrue(source.usingGyro());
        Pose2d first = pose.update(new Rotation2d(config.getGyroAngle()), wheels());
        assertEquals(0.0, first.getRotation().getDegrees(), kTolDeg);

        step(source, 10.0, kLoop); // and a real turn still counts
        Pose2d turned = pose.update(new Rotation2d(config.getGyroAngle()), wheels());
        assertEquals(10.0, turned.getRotation().getDegrees(), kTolDeg);
    }

    @Test
    void aNavXUnusableAtConstructionDoesNotJumpWhenItBecomesUsable() {
        navxReady = false;
        navxDeg = 37.0;
        HeadingSource source = newSource();
        assertFalse(source.usingGyro());
        double atConstruction = degrees(source);

        // Calibration finishes before the first loop.
        navxReady = true;
        source.update(nowSec);
        assertEquals(atConstruction, degrees(source), kTolDeg);
        run(source, 50, 0.0);
        assertTrue(source.usingGyro());
        assertEquals(atConstruction, degrees(source), kTolDeg);
    }

    @Test
    void aNavXThatDropsBeforeTheFirstLoopKeepsItsStartingAngle() {
        navxDeg = 37.0;
        HeadingSource source = newSource();
        navxReady = false;
        navxSending = false;
        source.update(nowSec);
        assertFalse(source.usingGyro());
        assertEquals(37.0, degrees(source), kTolDeg);
    }

    @Test
    void aNavXThatHasSentNothingIsNotTrusted() {
        navxCount = 0;
        navxSending = false;
        HeadingSource source = newSource();
        assertFalse(source.usingGyro());
        run(source, 50, 0.0);
        assertFalse(source.usingGyro());
    }

    @Test
    void constructionDoesNotReadTheWheels() {
        // In Drive the modules do not exist yet at this point, so reading them would crash.
        new HeadingSource(
                () -> false,
                () -> 0,
                () -> Rotation2d.kZero,
                () -> fail("read the kinematics"),
                () -> fail("read the wheels"));
    }

    @Test
    void aNavXThatStopsSendingIsNoticedBeforeItsDriverSaysSo() {
        HeadingSource source = newSource();
        SwerveDriveConfig config = Drive.swerveConfig(source);
        run(source, 10, 2.0);
        assertEquals(20.0, config.getGyroAngle().in(Degrees), kTolDeg);

        // The data stops while the robot turns, and the driver still says the navX is connected.
        navxSending = false;
        run(source, 6, 2.0);
        assertFalse(source.usingGyro());

        // Nothing turned in the meantime is lost.
        assertEquals(robotDeg, config.getGyroAngle().in(Degrees), kTolDeg);
        run(source, 20, 2.0);
        assertEquals(robotDeg, config.getGyroAngle().in(Degrees), kTolDeg);
    }

    @Test
    void aFewMissedReadingsDoNotDropTheNavX() {
        HeadingSource source = newSource();
        run(source, 10, 1.0);
        for (int i = 0; i < 20; i++) {
            navxSending = false;
            run(source, 3, 0.0);
            navxSending = true;
            run(source, 1, 0.0);
            assertTrue(source.usingGyro());
        }
    }

    @Test
    void aDropoutAndReconnectWhileTurningLosesNoRotation() {
        HeadingSource source = newSource();
        run(source, 10, 2.0);
        navxSending = false;
        run(source, 30, 2.0);
        assertFalse(source.usingGyro());

        navxDeg = 0.0; // it rebooted
        navxSending = true;
        run(source, 40, 2.0);
        assertTrue(source.usingGyro());
        assertEquals(robotDeg, degrees(source), kTolDeg);
    }

    @Test
    void aStallOnTheWheelsCountsOnlyTheRealTurn() {
        HeadingSource source = newSource();
        run(source, 10, 0.0);
        navxSending = false;
        run(source, 10, 0.0);
        assertFalse(source.usingGyro());

        // The robot turned 5 degrees at the very end of a one second stall.
        step(source, 5.0, 1.0);
        assertEquals(5.0, degrees(source), kTolDeg);
    }

    @Test
    void resettingThePoseOnTheWheelsHoldsThroughAReconnect() {
        HeadingSource source = newSource();
        SwerveDrivePoseEstimator pose =
                new SwerveDrivePoseEstimator(
                        kinematics, new Rotation2d(source.gyroAngle()), wheels(), Pose2d.kZero);
        run(source, 10, 2.0);
        navxSending = false;
        run(source, 20, 2.0);
        assertFalse(source.usingGyro());

        // zeroHeading, as the swerve library does it.
        pose.resetPosition(new Rotation2d(source.gyroAngle()), wheels(), Pose2d.kZero);
        navxDeg = 0.0;
        navxSending = true;
        run(source, 40, 1.0);
        assertTrue(source.usingGyro());
        Pose2d after = pose.update(new Rotation2d(source.gyroAngle()), wheels());
        assertEquals(40.0, after.getRotation().getDegrees(), kTolDeg);
    }
}
