package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.units.measure.Angle;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;

/**
 * Feeds {@link HeadingFallback} from the navX and the wheels, and gives the swerve library its gyro
 * input. Kept apart from {@link Drive} so tests can run it without building a whole drivetrain.
 *
 * <p>Create it before the swerve drive. The swerve library reads the gyro once while it is being
 * built and measures the starting pose from that reading, so the constructor reads the navX first.
 * A navX already at a non-zero angle (robot code restarted without a power cycle) would otherwise
 * turn the pose on the first loop.
 */
class HeadingSource {
    /**
     * How long the navX may go without a new reading before it counts as gone. Its driver can go on
     * saying it is connected for about a second after the data stops. The navX sends about one
     * reading per loop, so this is several missed in a row.
     */
    static final double kStaleSeconds = 0.1;

    private final HeadingFallback fallback = new HeadingFallback();
    private final BooleanSupplier navxReady;
    private final DoubleSupplier navxUpdateCount;
    private final Supplier<Rotation2d> navxHeading;
    private final Supplier<SwerveDriveKinematics> kinematicsSource;
    private final Supplier<SwerveModulePosition[]> modulePositions;

    private double lastUpdateCount;
    private double lastReadingSec = Double.NaN;
    private double lastUpdateSec = Double.NaN;
    private SwerveDriveKinematics kinematics;
    private SwerveModulePosition[] lastPositions;

    /**
     * @param navxReady whether the navX says it is connected and not calibrating
     * @param navxUpdateCount how many readings the navX has sent; it stops when the data does
     * @param navxHeading the navX heading, counter-clockwise positive
     * @param kinematics the drive's kinematics. This and the positions are not read until the first
     *     {@link #update}, because the modules do not exist yet here.
     * @param modulePositions how far each wheel has rolled and where it points
     */
    HeadingSource(
            BooleanSupplier navxReady,
            DoubleSupplier navxUpdateCount,
            Supplier<Rotation2d> navxHeading,
            Supplier<SwerveDriveKinematics> kinematics,
            Supplier<SwerveModulePosition[]> modulePositions) {
        this.navxReady = navxReady;
        this.navxUpdateCount = navxUpdateCount;
        this.navxHeading = navxHeading;
        this.kinematicsSource = kinematics;
        this.modulePositions = modulePositions;
        lastUpdateCount = navxUpdateCount.getAsDouble();
        fallback.update(
                navxReady.getAsBoolean() && lastUpdateCount > 0, true, navxHeading.get(), 0.0, 0.0);
    }

    /** Takes this loop's navX reading and wheel positions. Call once per loop, before odometry. */
    void update(double nowSec) {
        double dt = Double.isNaN(lastUpdateSec) ? 0.0 : nowSec - lastUpdateSec;
        lastUpdateSec = nowSec;

        double updateCount = navxUpdateCount.getAsDouble();
        boolean newReading = updateCount != lastUpdateCount;
        lastUpdateCount = updateCount;
        if (newReading || Double.isNaN(lastReadingSec)) {
            lastReadingSec = nowSec;
        }
        boolean sending = nowSec - lastReadingSec < kStaleSeconds;

        fallback.update(
                navxReady.getAsBoolean() && sending, newReading, navxHeading.get(), wheelTurn(), dt);
    }

    /**
     * How far the robot turned since the last call, in radians. It comes from how far the wheels
     * rolled, not their speed, so a long loop does not stretch one speed sample over the whole gap.
     */
    private double wheelTurn() {
        if (kinematics == null) {
            kinematics = kinematicsSource.get();
        }
        SwerveModulePosition[] positions = modulePositions.get();
        double turn =
                lastPositions == null ? 0.0 : kinematics.toTwist2d(lastPositions, positions).dtheta;
        lastPositions = positions;
        return turn;
    }

    /** The gyro input for the swerve library: the navX while it is usable, otherwise the wheels. */
    Angle gyroAngle() {
        return Degrees.of(fallback.get().getDegrees());
    }

    /** True while the heading comes from the navX, false while it comes from the wheels. */
    boolean usingGyro() {
        return fallback.usingGyro();
    }
}
