package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hermit's heading for odometry and field-relative driving: the navX while it is connected, and the
 * wheels' measured turn rate after it drops.
 *
 * <p>The navX library keeps returning its last angle after the USB link drops, so a frozen heading
 * would point field-relative driving and PathPlanner autos the wrong way. While the navX is gone,
 * this adds up the wheels' turn rate from the last good heading. When the navX comes back, it
 * resumes from the wheel heading instead of jumping to the navX's own value, so the pose never
 * jumps mid-match.
 *
 * <p>A navX that has just reconnected is not trusted at once: USB can answer before it has a usable
 * heading (it may still be calibrating), so it must stay usable for {@link #kRetrustSeconds}
 * without a break before the heading follows it again.
 */
public class HeadingFallback {
    /** How long the navX must stay usable, without a break, before the heading follows it again. */
    public static final double kRetrustSeconds = 0.5;

    private Rotation2d heading = Rotation2d.kZero;

    /** navX angle plus this is the heading. Set when the navX comes back so the heading is smooth. */
    private Rotation2d gyroOffset = Rotation2d.kZero;

    private boolean usingGyro = true;
    private boolean wasGyroUsable = false;
    private double usableSeconds = 0.0;

    /**
     * Updates the heading. Call once per loop, before odometry reads {@link #get()}.
     *
     * @param gyroUsable whether the navX answered this loop and has a heading it can report (it is
     *     connected and not calibrating)
     * @param gyroHeading the navX heading, counter-clockwise positive
     * @param wheelOmega the robot's turn rate measured from the modules, in radians per second,
     *     counter-clockwise positive
     * @param dt seconds since the last call. A step that is not positive and finite, or a turn rate
     *     that is not finite, adds no turn.
     * @return the heading to use this loop
     */
    public Rotation2d update(
            boolean gyroUsable, Rotation2d gyroHeading, double wheelOmega, double dt) {
        double step = Double.isFinite(dt) && dt > 0.0 ? dt : 0.0;
        double omega = Double.isFinite(wheelOmega) ? wheelOmega : 0.0;
        // Only time between two usable readings counts: the navX was still gone before the first one.
        usableSeconds = gyroUsable && wasGyroUsable ? usableSeconds + step : 0.0;
        wasGyroUsable = gyroUsable;
        if (gyroUsable && (usingGyro || usableSeconds >= kRetrustSeconds)) {
            if (!usingGyro) {
                gyroOffset = heading.minus(gyroHeading);
            }
            heading = gyroHeading.plus(gyroOffset);
            usingGyro = true;
        } else {
            heading = heading.plus(Rotation2d.fromRadians(omega * step));
            usingGyro = false;
        }
        return heading;
    }

    /** The heading from the last {@link #update}. */
    public Rotation2d get() {
        return heading;
    }

    /** True while the heading comes from the navX, false while it comes from the wheels. */
    public boolean usingGyro() {
        return usingGyro;
    }
}
