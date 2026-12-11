// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertDoesNotThrow;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.path.PathPlannerPath;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Filesystem;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashSet;
import java.util.Set;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.Test;

/**
 * Every {@code .auto} in {@code deploy/pathplanner/autos} must reference {@code .path} files that
 * exist and parse, so a renamed, deleted or broken path fails the build instead of auto selection
 * on the field.
 */
class AutoPathsTest {
    /** In a PathPlanner auto only path commands carry a {@code pathName}. */
    private static final Pattern PATH_NAME = Pattern.compile("\"pathName\"\\s*:\\s*\"([^\"]+)\"");

    @Test
    void everyAutoReferencesPathsThatExist() throws IOException {
        assertTrue(HAL.initialize(500, 0));
        Path pathplanner = Filesystem.getDeployDirectory().toPath().resolve("pathplanner");
        Path autosDir = pathplanner.resolve("autos");
        Path pathsDir = pathplanner.resolve("paths");

        Set<String> pathNames = new HashSet<>();
        try (Stream<Path> files = Files.walk(pathsDir)) {
            files
                    .filter(f -> f.toString().endsWith(".path"))
                    .forEach(f -> pathNames.add(stripExtension(f.getFileName().toString())));
        }
        assertFalse(pathNames.isEmpty(), "no .path files under " + pathsDir);

        Set<String> autos = new HashSet<>();
        try (Stream<Path> files = Files.walk(autosDir)) {
            for (Path auto : files.filter(f -> f.toString().endsWith(".auto")).toList()) {
                autos.add(auto.getFileName().toString());
                Matcher matcher = PATH_NAME.matcher(Files.readString(auto));
                while (matcher.find()) {
                    String name = matcher.group(1);
                    assertTrue(
                            pathNames.contains(name),
                            auto.getFileName() + " references missing path '" + name + "'");
                    assertDoesNotThrow(
                            () -> PathPlannerPath.fromPathFile(name),
                            auto.getFileName() + " references path '" + name + "' that does not load");
                }
            }
        }
        assertFalse(autos.isEmpty(), "no .auto files under " + autosDir);
    }

    private static String stripExtension(String filename) {
        int dot = filename.lastIndexOf('.');
        return dot > 0 ? filename.substring(0, dot) : filename;
    }
}
