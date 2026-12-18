package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import org.junit.jupiter.api.Test;

/**
 * The real {@link Drive} hands the swerve library the fallback heading as its gyro input: with the
 * navX unusable and the wheels turning, that input follows the wheels, not the frozen navX.
 *
 * <p>This checks the input, not the library's own use of it: in simulation YAMS ignores the gyro
 * supplier and uses its simulated gyro, so only the robot shows the library reading it (YAMS
 * 2026.10.03 {@code SwerveDrive.getGyroAngle} reads the supplier live on a real robot).
 */
class DriveHeadingFallbackTest {
    @Test
    void gyroInputFollowsTheWheelsWhenTheNavXIsUnusable() {
        assertTrue(HAL.initialize(500, 0));
        Drive drive = new Drive();
        drive.setHeadingSourcesForTest(() -> false, () -> Math.PI / 2);

        double t = 100.0;
        drive.updateHeading(t); // first call only stamps the time
        for (int i = 0; i < 50; i++) {
            t += 0.02;
            drive.updateHeading(t);
        }

        assertEquals(90.0, drive.gyroSourceDegreesForTest(), 1.0);
    }
}
