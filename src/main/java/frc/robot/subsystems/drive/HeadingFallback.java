package frc.robot.subsystems.drive;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * Hermit's heading: the navX while it sends readings, the wheels while it does not.
 *
 * <p>After the USB cable comes loose the navX library keeps returning its last angle, and for about
 * a second it still says it is connected. A frozen heading points field-relative driving and autos
 * the wrong way. When the navX comes back (it may have restarted at 0), it continues from the wheel
 * heading, so the heading never jumps.
 */
class HeadingFallback {
    /** Loops in a row without a new reading before the navX counts as gone (0.1 s). */
    static final int kLostLoops = 5;
    /** Good loops in a row before a navX that was gone is used again (0.5 s). */
    static final int kTrustLoops = 25;

    private Rotation2d heading;
    /** navX angle plus this is the heading. */
    private Rotation2d offset = Rotation2d.kZero;

    private boolean usingGyro;
    private double lastCount;
    private int missedLoops = 0;
    private int goodLoops = 0;
    private boolean passedOverLast = false;

    /** The swerve library measures the starting pose from the first heading, so read the navX now. */
    HeadingFallback(Rotation2d gyro, double readingCount) {
        heading = gyro;
        lastCount = readingCount;
        usingGyro = readingCount > 0; // nothing received yet: wait for it like after a dropout
    }

    /** Call once per loop, before odometry. {@code wheelTurn} is the turn since the last call. */
    void update(boolean gyroReady, double readingCount, Rotation2d gyro, Rotation2d wheelTurn) {
        boolean newReading = gyroReady && readingCount != lastCount;
        lastCount = readingCount;
        // The first reading after a gap can have been taken earlier in the gap, while the wheels
        // kept turning. Pass it over once, so it cannot pull the heading back.
        boolean maybeLate = newReading && missedLoops > 0 && !passedOverLast;
        if (newReading) {
            passedOverLast = maybeLate;
        }
        boolean useReading = newReading && !maybeLate;
        missedLoops = newReading ? 0 : missedLoops + 1;
        goodLoops = missedLoops < kLostLoops && gyroReady ? goodLoops + 1 : 0;

        heading = heading.plus(wheelTurn);
        if (!gyroReady || missedLoops >= kLostLoops) {
            usingGyro = false;
        } else if (useReading && usingGyro) {
            heading = gyro.plus(offset);
        } else if (useReading && goodLoops >= kTrustLoops) {
            offset = heading.minus(gyro);
            usingGyro = true;
        }
    }

    Rotation2d get() {
        return heading;
    }

    boolean usingGyro() {
        return usingGyro;
    }
}
