package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hermit's heading for odometry and field-relative driving: the navX while it is usable, and the
 * turn measured from the wheels after it drops.
 *
 * <p>The navX library keeps returning its last angle after the USB link drops, so a frozen heading
 * would point field-relative driving and PathPlanner autos the wrong way. While the navX is gone,
 * this adds up the wheels' turns from the last good heading. When the navX comes back, it resumes
 * from the wheel heading instead of jumping to the navX's own value, so the pose never jumps
 * mid-match.
 *
 * <p>A dropout is only noticed a few loops after the last new reading. The wheels' turns since that
 * reading are kept and added when it is, so they are not lost.
 *
 * <p>A navX that has just reconnected is not trusted at once: USB can answer before it has a usable
 * heading (it may still be calibrating), so it must stay usable for {@link #kRetrustSeconds}
 * without a break before the heading follows it again.
 */
public class HeadingFallback {
    /** How long the navX must stay usable, without a break, before the heading follows it again. */
    public static final double kRetrustSeconds = 0.5;

    /** The most one loop counts toward the wait, so a long stall cannot stand in for readings. */
    public static final double kMaxCountedStepSeconds = 0.04;

    private Rotation2d heading = Rotation2d.kZero;

    /** navX angle plus this is the heading. Set when the navX comes back so the heading is smooth. */
    private Rotation2d gyroOffset = Rotation2d.kZero;

    /** The wheels' turn since the last navX reading the heading followed, in radians. */
    private double turnSinceReading = 0.0;

    private boolean usingGyro = true;
    private boolean wasGyroUsable = false;
    private double usableSeconds = 0.0;

    /**
     * Updates the heading. Call once per loop, before odometry reads {@link #get()}.
     *
     * @param gyroUsable whether the navX has a heading it can report (it is connected, sending and
     *     not calibrating). A heading that is not finite counts as unusable.
     * @param newReading whether the navX sent a new reading since the last call
     * @param gyroHeading the navX heading, counter-clockwise positive
     * @param wheelTurn how far the robot turned since the last call, measured from the wheels, in
     *     radians, counter-clockwise positive. Ignored if not finite.
     * @param dt seconds since the last call. Ignored if not positive and finite.
     * @return the heading to use this loop
     */
    public Rotation2d update(
            boolean gyroUsable, boolean newReading, Rotation2d gyroHeading, double wheelTurn, double dt) {
        boolean usable = gyroUsable && Double.isFinite(gyroHeading.getRadians());
        double turn = Double.isFinite(wheelTurn) ? wheelTurn : 0.0;
        double step = Double.isFinite(dt) && dt > 0.0 ? Math.min(dt, kMaxCountedStepSeconds) : 0.0;

        // Only time between two usable readings counts: the navX was still gone before the first one.
        usableSeconds = usable && wasGyroUsable ? usableSeconds + step : 0.0;
        wasGyroUsable = usable;

        if (usingGyro) {
            turnSinceReading += turn;
            if (!usable) {
                heading = heading.plus(Rotation2d.fromRadians(turnSinceReading));
                usingGyro = false;
            } else if (newReading) {
                heading = gyroHeading.plus(gyroOffset);
                turnSinceReading = 0.0;
            }
        } else {
            heading = heading.plus(Rotation2d.fromRadians(turn));
            // Only a new reading matches the wheel heading of this loop.
            if (usable && newReading && usableSeconds >= kRetrustSeconds) {
                gyroOffset = heading.minus(gyroHeading);
                turnSinceReading = 0.0;
                usingGyro = true;
            }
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
