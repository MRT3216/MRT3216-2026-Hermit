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
    /** Wheel turn since the last reading under which a late one is as good as a current one. */
    static final double kStillDeg = 1.0;
    /** Loops without a reading it could use before {@link #usingGyro} says the wheels (0.2 s). */
    static final int kUnusedLoops = 10;

    private Rotation2d heading;
    /** navX angle plus this is the heading. */
    private Rotation2d offset = Rotation2d.kZero;

    private boolean usingGyro;
    private double lastCount;
    private int missedLoops = 0;
    private int goodLoops = 0;
    private double turnedDeg = 0;
    private int unusedLoops = 0;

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
        // A reading that follows a gap can have been taken earlier in the gap. Unless the wheels have
        // hardly turned since the last one, pass it over: it must not pull the heading back or set a
        // wrong offset.
        turnedDeg += Math.abs(wheelTurn.getDegrees());
        boolean useReading = newReading && (missedLoops == 0 || turnedDeg < kStillDeg);
        if (newReading) {
            turnedDeg = 0;
        }
        missedLoops = newReading ? 0 : missedLoops + 1;
        // Readings can keep coming with none usable, as when they are slow while the robot turns.
        unusedLoops = useReading ? 0 : unusedLoops + 1;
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

    /** False also while readings arrive but none can be used, so Drive raises its alert. */
    boolean usingGyro() {
        return usingGyro && unusedLoops < kUnusedLoops;
    }
}
