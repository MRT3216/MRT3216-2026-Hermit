package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

/** {@link HeadingFallback} with a fake navX. The wheels always see the robot's real turns. */
class HeadingFallbackTest {
    private boolean ready = true;
    private boolean sending = true;
    private double count = 1;
    private double navxDeg = 37.0; // robot code restarted, navX did not
    private double robotDeg = 37.0;
    private final HeadingFallback heading =
            new HeadingFallback(Rotation2d.fromDegrees(navxDeg), count);

    /** Loops in which the robot turns; the navX sees it only while it is sending. */
    private void run(int loops, double turnDeg) {
        for (int i = 0; i < loops; i++) {
            robotDeg += turnDeg;
            if (sending) {
                navxDeg += turnDeg;
                count++;
            }
            heading.update(
                    ready, count, Rotation2d.fromDegrees(navxDeg), Rotation2d.fromDegrees(turnDeg));
            assertHeading();
        }
    }

    private void assertHeading() {
        assertEquals(0, heading.get().minus(Rotation2d.fromDegrees(robotDeg)).getDegrees(), 1e-6);
    }

    @Test
    void startsAtTheNavXAngleAndFollowsIt() {
        assertHeading();
        run(10, 0.0);
        // The navX wins over the wheels while it works.
        heading.update(true, ++count, Rotation2d.fromDegrees(50), Rotation2d.fromDegrees(1));
        assertEquals(50, heading.get().getDegrees(), 1e-6);
        assertTrue(heading.usingGyro());
    }

    @Test
    void aLooseCableUsesTheWheelsEvenWhileTheDriverStillSaysConnected() {
        run(10, 2.0);
        sending = false; // the angle freezes, ready stays true
        run(40, 5.0);
        assertFalse(heading.usingGyro());
        ready = false;
        run(40, 5.0);
        assertFalse(heading.usingGyro());
    }

    @Test
    void aRestartedNavXTakesOverWithoutAJump() {
        run(10, 2.0);
        sending = false;
        ready = false;
        run(30, 5.0);
        sending = true;
        ready = true;
        navxDeg = 0.0;
        run(HeadingFallback.kTrustLoops - 1, 5.0);
        assertFalse(heading.usingGyro());
        run(20, 5.0);
        assertTrue(heading.usingGyro());
    }

    @Test
    void aReadingThatResetsDuringTheWaitIsHarmless() {
        ready = false;
        run(5, 0.0);
        ready = true;
        navxDeg = 170.0;
        run(HeadingFallback.kTrustLoops - 1, 0.0);
        ready = false; // the wait starts over
        run(1, 0.0);
        ready = true;
        navxDeg = 0.0;
        run(HeadingFallback.kTrustLoops - 1, 1.0);
        assertFalse(heading.usingGyro());
        run(5, 1.0);
        assertTrue(heading.usingGyro());
    }

    @Test
    void aFewMissedReadingsDoNotDropTheNavX() {
        for (int i = 0; i < 20; i++) {
            sending = false;
            run(4, 0.0); // under the 5 that count as gone
            sending = true;
            run(1, 0.0);
            assertTrue(heading.usingGyro());
        }
    }

    @Test
    void aNavXThatHasSentNothingAtStartupDoesNotTurnTheHeadingLater() {
        HeadingFallback late = new HeadingFallback(Rotation2d.kZero, 0);
        for (int i = 1; i <= 50; i++) {
            late.update(true, i, Rotation2d.fromDegrees(37), Rotation2d.kZero);
            assertEquals(0, late.get().getDegrees(), 1e-6);
        }
        assertTrue(late.usingGyro());
    }

    /** One loop of a robot turning {@code turnDeg}, with the navX angle that arrived, if any. */
    private void loop(double turnDeg, Double arrivedDeg) {
        robotDeg += turnDeg;
        if (arrivedDeg != null) {
            navxDeg = arrivedDeg;
            count++;
        }
        heading.update(ready, count, Rotation2d.fromDegrees(navxDeg), Rotation2d.fromDegrees(turnDeg));
    }

    @Test
    void aLateReadingDoesNotPullTheHeadingBack() {
        run(10, 5.0);
        double gapStartDeg = robotDeg;
        for (int i = 0; i < 3; i++) {
            loop(5.0, null);
            assertHeading();
        }
        loop(5.0, gapStartDeg + 5.0); // taken in the first loop of the gap, arrives in the fourth
        assertHeading();
        assertTrue(heading.usingGyro());
        loop(5.0, robotDeg + 5.0 + 0.5); // current again, so the navX wins over the wheels
        assertEquals(robotDeg + 0.5, heading.get().getDegrees(), 1e-6);
    }

    @Test
    void lateReadingsAfterTwoGapsInARowDoNotPullTheHeadingBack() {
        run(10, 5.0);
        for (int gap = 0; gap < 2; gap++) {
            double gapStartDeg = robotDeg;
            for (int i = 0; i < 3; i++) {
                loop(5.0, null);
            }
            loop(5.0, gapStartDeg + 5.0);
            assertHeading();
        }
    }

    @Test
    void aLateReadingThatArrivesAfterTheRobotStopsDoesNotPullTheHeadingBack() {
        run(10, 5.0);
        double gapStartDeg = robotDeg;
        for (int i = 0; i < 3; i++) {
            loop(5.0, null);
        }
        loop(0.0, gapStartDeg + 5.0);
        assertHeading();
    }

    @Test
    void aLateReadingDoesNotSetTheOffsetWhenTheNavXComesBack() {
        sending = false;
        ready = false;
        run(30, 5.0);
        ready = true;
        sending = true;
        run(HeadingFallback.kTrustLoops - 2, 5.0);
        double lateDeg = navxDeg + 5.0;
        sending = false;
        run(2, 5.0);
        loop(5.0, lateDeg); // old by two loops, on the loop where the wait is over
        assertHeading();
        assertFalse(heading.usingGyro());
        navxDeg = robotDeg;
        sending = true;
        run(5, 5.0);
        assertTrue(heading.usingGyro());
    }

    @Test
    void readingsOnEveryOtherLoopAreStillFollowed() {
        for (int i = 0; i < 10; i++) {
            loop(0.0, null);
            loop(0.0, 40.0); // the navX has moved 3 degrees that the wheels did not see
        }
        assertEquals(40.0, heading.get().getDegrees(), 1e-6);
    }

    @Test
    void lateReadingsFromGapAfterGapNeverPullTheHeadingBack() {
        run(10, 5.0);
        for (int gap = 0; gap < 8; gap++) {
            double gapStartDeg = robotDeg;
            for (int i = 0; i < 3; i++) {
                loop(5.0, null);
                assertHeading();
            }
            loop(5.0, gapStartDeg + 5.0);
            assertHeading();
        }
    }

    @Test
    void everyOtherLoopReadingsAfterADropoutSetNoWrongOffset() {
        sending = false;
        ready = false;
        run(30, 5.0);
        ready = true;
        for (int i = 1; i <= 40; i++) {
            // Readings on the odd loops; the one on loop 31 was taken on loop 30.
            double takenDeg = robotDeg + (i == 31 ? 0.0 : 5.0);
            loop(5.0, i % 2 == 1 ? takenDeg : null);
            assertHeading();
        }
        navxDeg = robotDeg;
        sending = true;
        run(5, 5.0);
        assertTrue(heading.usingGyro());
    }

    @Test
    void readingsThatCannotBeUsedForTooLongFallBackToTheWheelsUntilTheRobotStops() {
        run(10, 5.0);
        for (int i = 0; i < HeadingFallback.kUnusedLoops; i++) {
            assertTrue(heading.usingGyro());
            loop(5.0, i % 2 == 1 ? robotDeg : null); // every other loop, so none can be used
        }
        assertFalse(heading.usingGyro()); // Drive raises the wheel-heading alert
        assertHeading();
        navxDeg = robotDeg;
        run(HeadingFallback.kTrustLoops, 0.0);
        assertTrue(heading.usingGyro());
    }
}
