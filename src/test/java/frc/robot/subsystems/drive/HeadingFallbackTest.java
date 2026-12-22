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

        // The navX comes back reading 0 (it rebooted) and stays usable. The heading stays at 90.
        Rotation2d heading = runOneSecond(fallback, true, Rotation2d.kZero, 0.0);
        assertEquals(90, heading.getDegrees(), 1e-3);
        assertTrue(fallback.usingGyro());

        // From then on the navX's turns count again.
        heading = fallback.update(true, Rotation2d.fromDegrees(15), 0.0, kLoop);
        assertEquals(105, heading.getDegrees(), 1e-3);
    }

    @Test
    void aNavXThatJustReconnectedIsNotTrustedYet() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        runOneSecond(fallback, false, Rotation2d.kZero, 0.0);

        // USB answers again but the reading is garbage (still calibrating). Not trusted for a while.
        Rotation2d garbage = Rotation2d.fromDegrees(170);
        int loops = (int) Math.round(HeadingFallback.kRetrustSeconds / kLoop) - 2;
        for (int i = 0; i < loops; i++) {
            Rotation2d heading = fallback.update(true, garbage, 0.0, kLoop);
            assertFalse(fallback.usingGyro());
            assertEquals(0, heading.getDegrees(), kTolDeg);
        }
    }

    @Test
    void aFlickeringNavXRestartsTheWait() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        runOneSecond(fallback, false, Rotation2d.kZero, 0.0);

        int almost = (int) Math.round(HeadingFallback.kRetrustSeconds / kLoop) - 2;
        for (int i = 0; i < almost; i++) {
            fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        }
        fallback.update(false, Rotation2d.kZero, 0.0, kLoop); // a dropout resets the wait
        for (int i = 0; i < almost; i++) {
            fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
            assertFalse(fallback.usingGyro());
        }
        runOneSecond(fallback, true, Rotation2d.kZero, 0.0);
        assertTrue(fallback.usingGyro());
    }

    @Test
    void theWheelsKeepTurningTheHeadingDuringTheRetrustWait() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        runOneSecond(fallback, false, Rotation2d.kZero, 0.0);

        // The robot turns at 90 degrees per second while the navX, back at 40, is not trusted yet.
        Rotation2d navx = Rotation2d.fromDegrees(40);
        double expected = 0.0;
        fallback.update(true, navx, Math.PI / 2, kLoop);
        while (!fallback.usingGyro()) {
            expected += 90 * kLoop;
            assertEquals(expected, fallback.get().getDegrees(), 1e-3);
            fallback.update(true, navx, Math.PI / 2, kLoop);
        }

        // Trusting it again keeps the wheel heading, then follows the navX's turns from there.
        assertEquals(45, expected, 2 * 90 * kLoop);
        assertEquals(expected, fallback.get().getDegrees(), 1e-3);
        Rotation2d heading = fallback.update(true, Rotation2d.fromDegrees(50), 0.0, kLoop);
        assertEquals(expected + 10, heading.getDegrees(), 1e-3);
    }

    @Test
    void startingWithAnUnusableNavXMovesToItWithoutAJump() {
        HeadingFallback fallback = new HeadingFallback();
        runOneSecond(fallback, false, Rotation2d.kZero, 0.0); // calibrating at power-on
        assertFalse(fallback.usingGyro());

        Rotation2d heading = runOneSecond(fallback, true, Rotation2d.fromDegrees(37), 0.0);
        assertTrue(fallback.usingGyro());
        assertEquals(0, heading.getDegrees(), 1e-3);
        heading = fallback.update(true, Rotation2d.fromDegrees(47), 0.0, kLoop);
        assertEquals(10, heading.getDegrees(), 1e-3);
    }

    @Test
    void aSecondDropoutAcrossTheHalfTurnStaysSmooth() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.fromDegrees(100), 0.0, kLoop);
        runOneSecond(fallback, false, Rotation2d.fromDegrees(100), Math.PI / 3); // 160
        runOneSecond(fallback, true, Rotation2d.kZero, 0.0); // back, reading 0
        assertTrue(fallback.usingGyro());
        assertEquals(160, fallback.get().getDegrees(), 1e-3);

        // The second dropout turns past 180 degrees: 160 + 60 is -140.
        runOneSecond(fallback, false, Rotation2d.kZero, Math.PI / 3);
        assertHeading(-140, fallback.get());
        runOneSecond(fallback, true, Rotation2d.fromDegrees(-170), 0.0);
        assertTrue(fallback.usingGyro());
        assertHeading(-140, fallback.get());

        // The navX itself crossing 180 degrees is a 20 degree turn, not a 340 degree one.
        assertHeading(-160, fallback.update(true, Rotation2d.fromDegrees(170), 0.0, kLoop));
    }

    @Test
    void oneReadingAfterALongStallIsNotEnoughToTrustTheNavX() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.kZero, 0.0, kLoop);
        fallback.update(false, Rotation2d.kZero, 0.0, kLoop);

        // The stall happened while the navX was gone, so it does not count toward the wait.
        fallback.update(true, Rotation2d.fromDegrees(170), 0.0, 2 * HeadingFallback.kRetrustSeconds);
        assertFalse(fallback.usingGyro());
        assertEquals(0, fallback.get().getDegrees(), kTolDeg);
    }

    @Test
    void badTimeStepsAndTurnRatesAddNoTurn() {
        HeadingFallback fallback = new HeadingFallback();
        fallback.update(true, Rotation2d.fromDegrees(20), 0.0, kLoop);
        for (double bad : new double[] {Double.NaN, Double.POSITIVE_INFINITY, -1.0, 0.0}) {
            fallback.update(false, Rotation2d.kZero, 1.0, bad);
            assertEquals(20, fallback.get().getDegrees(), kTolDeg);
        }
        for (double bad : new double[] {Double.NaN, Double.NEGATIVE_INFINITY}) {
            fallback.update(false, Rotation2d.kZero, bad, kLoop);
            assertEquals(20, fallback.get().getDegrees(), kTolDeg);
        }

        // The navX coming back is not poisoned by them either.
        runOneSecond(fallback, true, Rotation2d.kZero, 0.0);
        assertTrue(fallback.usingGyro());
        assertEquals(20, fallback.get().getDegrees(), 1e-3);
    }

    /** Compares headings as angles, so -180 and 180 count as the same. */
    private static void assertHeading(double expectedDeg, Rotation2d actual) {
        assertEquals(0, actual.minus(Rotation2d.fromDegrees(expectedDeg)).getDegrees(), 1e-3);
    }
}
