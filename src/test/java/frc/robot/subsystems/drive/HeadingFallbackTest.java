package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/**
 * {@link HeadingFallback} with a fake navX: a disconnected navX that keeps returning its last angle
 * must not freeze the heading.
 */
class HeadingFallbackTest {
    private static final double kLoop = 0.02;
    private static final double kTolDeg = 1e-6;

    /** Runs one second of loops with the given navX state and wheel turn rate. */
    private static Rotation2d runOneSecond(
            HeadingFallback fallback, boolean connected, Rotation2d navx, double omega) {
        Rotation2d heading = fallback.get();
        for (int i = 0; i < 50; i++) {
            heading = fallback.update(connected, navx, omega, kLoop);
        }
        return heading;
    }

    @Test
    void followsTheNavXWhileConnected() {
        HeadingFallback fallback = new HeadingFallback();
        Rotation2d heading = fallback.update(true, Rotation2d.fromDegrees(30), 0.0, kLoop);
        assertEquals(30, heading.getDegrees(), kTolDeg);
        assertTrue(fallback.usingGyro());
    }

    @Test
    void disconnectedNavXWithAFrozenAngleUsesTheWheels() {
        HeadingFallback fallback = new HeadingFallback();
        Rotation2d frozen = Rotation2d.fromDegrees(10);
        fallback.update(true, frozen, 0.0, kLoop);

        // The USB link drops; the navX keeps reporting 10 degrees while the robot turns 90 degrees.
        Rotation2d heading = runOneSecond(fallback, false, frozen, Math.PI / 2);

        assertEquals(100, heading.getDegrees(), 1e-3);
        assertFalse(fallback.usingGyro());
    }

    @Test
    void reconnectingDoesNotMakeTheHeadingJump() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.fromDegrees(0), 0.0, kLoop);
        runOneSecond(fallback, false, Rotation2d.kZero, Math.PI / 2); // wheels: 90 degrees

        // The navX comes back reading 0 (it rebooted). The heading stays at 90.
        Rotation2d heading = fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        assertEquals(90, heading.getDegrees(), 1e-3);
        assertTrue(fallback.usingGyro());

        // From then on the navX's turns count again.
        heading = fallback.update(true, Rotation2d.fromDegrees(15), 0.0, kLoop);
        assertEquals(105, heading.getDegrees(), 1e-3);
    }
}
