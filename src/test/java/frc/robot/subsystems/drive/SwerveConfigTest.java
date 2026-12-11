package frc.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.robot.constants.Constants.DriveConstants;
import java.io.File;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import swervelib.parser.SwerveParser;
import swervelib.parser.json.ModuleJson;

/** Catches broken or mistyped YAGSL JSON before it reaches the robot. */
class SwerveConfigTest {
    @BeforeAll
    static void parse() {
        assertTrue(HAL.initialize(500, 0));
        SwerveParser.parse(new File(findDeployDir(), DriveConstants.kSwerveConfigDir));
    }

    /** Gradle runs tests from the project folder, VS Code from build/jni/release: search upward. */
    private static File findDeployDir() {
        File dir = new File(System.getProperty("user.dir")).getAbsoluteFile();
        while (dir != null) {
            File deploy = new File(dir, "src/main/deploy");
            if (deploy.isDirectory()) {
                return deploy;
            }
            dir = dir.getParentFile();
        }
        throw new IllegalStateException("Could not find src/main/deploy");
    }

    @Test
    void hasFourModulesWithUniqueCanIds() {
        assertEquals(4, SwerveParser.moduleJsons.length);
        Set<Integer> ids = new HashSet<>();
        for (ModuleJson module : SwerveParser.moduleJsons) {
            assertTrue(ids.add(module.drive.id), "Duplicate CAN ID " + module.drive.id);
            assertTrue(ids.add(module.angle.id), "Duplicate CAN ID " + module.angle.id);
            assertTrue(
                    ids.add(module.absoluteEncoder.id), "Duplicate CAN ID " + module.absoluteEncoder.id);
        }
    }

    @Test
    void frontLeftMatchesHermitWiring() {
        // Daniel confirmed (Dec 2026): Hermit's front-left module is drive 3, steer 4, CANcoder 5.
        ModuleJson frontLeft = SwerveParser.moduleJsons[0];
        assertEquals(3, frontLeft.drive.id);
        assertEquals(4, frontLeft.angle.id);
        assertEquals(5, frontLeft.absoluteEncoder.id);
        assertTrue(frontLeft.location.front > 0 && frontLeft.location.left > 0);
    }

    @Test
    void gyroIsCreatedInCode() {
        // YAGSL 2026.10.03 has no navX-over-USB type, so Drive.java owns the navX.
        assertEquals("custom", SwerveParser.swerveDriveJson.gyro.type);
    }
}
