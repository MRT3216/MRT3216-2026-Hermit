// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import org.junit.jupiter.api.Test;

/**
 * Builds the whole robot the way {@code Robot} does in simulation. A bad swerve JSON, a subsystem
 * that throws in its constructor, or a missing deploy file then fails the build instead of the
 * robot at power-on.
 *
 * <p>One test only: PathPlanner's AutoBuilder can be configured once per JVM.
 */
class RobotContainerTest {
    @Test
    void robotContainerBuildsInSimulation() {
        assertTrue(HAL.initialize(500, 0));
        RobotContainer container = new RobotContainer();
        container.getAutonomousCommand(); // reads the chooser; null when nothing is selected
    }
}
