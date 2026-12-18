package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;

import edu.wpi.first.hal.HAL;
import org.junit.jupiter.api.Test;

/**
 * The real {@link Drive} hands the swerve library the fallback heading: with the navX unusable and
 * the wheels turning, the yaw the swerve library sees follows the wheels, not the frozen navX.
 */
class DriveHeadingFallbackTest {
    @Test
    void swerveLibrarySeesTheWheelHeadingWhenTheNavXIsUnusable() {
        assertEquals(true, HAL.initialize(500, 0));
        Drive drive = new Drive();
        drive.setHeadingSourcesForTest(() -> false, () -> Math.PI / 2);

        double t = 100.0;
        drive.updateHeading(t); // first call only stamps the time
        for (int i = 0; i < 50; i++) {
            t += 0.02;
            drive.updateHeading(t);
        }

        System.out.println(
                "HEADINGDIAG fallback="
                        + drive.fallbackHeadingDegreesForTest()
                        + " gyro="
                        + drive.gyroYawDegreesForTest()
                        + " pose="
                        + drive.getPose().getRotation().getDegrees());
        assertEquals(
                90.0,
                drive.gyroYawDegreesForTest(),
                1.0,
                "gyro yaw "
                        + drive.gyroYawDegreesForTest()
                        + " deg, pose heading "
                        + drive.getPose().getRotation().getDegrees()
                        + " deg");
    }
}
