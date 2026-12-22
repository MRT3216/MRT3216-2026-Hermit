package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.geometry.Rotation2d;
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
    private final HeadingFallback fallback = new HeadingFallback();
    private final BooleanSupplier navxUsable;
    private final Supplier<Rotation2d> navxHeading;
    private final DoubleSupplier wheelOmega;

    private double lastUpdateSec = Double.NaN;

    /**
     * @param navxUsable whether the navX is connected and has a heading to report
     * @param navxHeading the navX heading, counter-clockwise positive
     * @param wheelOmega the robot's turn rate from the modules, in radians per second. Not read until
     *     the first {@link #update}, because the modules do not exist yet here.
     */
    HeadingSource(
            BooleanSupplier navxUsable, Supplier<Rotation2d> navxHeading, DoubleSupplier wheelOmega) {
        this.navxUsable = navxUsable;
        this.navxHeading = navxHeading;
        this.wheelOmega = wheelOmega;
        fallback.update(navxUsable.getAsBoolean(), navxHeading.get(), 0.0, 0.0);
    }

    /** Takes this loop's navX reading and wheel turn rate. Call once per loop, before odometry. */
    void update(double nowSec) {
        double dt = Double.isNaN(lastUpdateSec) ? 0.0 : nowSec - lastUpdateSec;
        lastUpdateSec = nowSec;
        fallback.update(navxUsable.getAsBoolean(), navxHeading.get(), wheelOmega.getAsDouble(), dt);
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
