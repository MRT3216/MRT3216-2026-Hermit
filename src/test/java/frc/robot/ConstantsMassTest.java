// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static edu.wpi.first.units.Units.Kilograms;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import frc.robot.constants.Constants.DriveConstants;
import java.io.File;
import java.nio.file.Files;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;

/**
 * PathPlanner's robot model wants the driving weight (bumpers and battery included). The mass in
 * {@code pathplanner/settings.json} must match {@link DriveConstants#kRobotMass}, or the path
 * follower plans for a different robot than the code describes.
 */
class ConstantsMassTest {
    private static final Pattern ROBOT_MASS = Pattern.compile("\"robotMass\"\\s*:\\s*([0-9.]+)");

    @Test
    void pathPlannerMassMatchesTheCodeMass() throws Exception {
        assertTrue(HAL.initialize(500, 0));
        File settings = new File(findDeployDir(), "pathplanner/settings.json");
        Matcher matcher = ROBOT_MASS.matcher(Files.readString(settings.toPath()));
        assertTrue(matcher.find(), "robotMass missing from " + settings);
        double pathPlannerKg = Double.parseDouble(matcher.group(1));
        assertEquals(DriveConstants.kRobotMass.in(Kilograms), pathPlannerKg, 1e-3);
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
}
