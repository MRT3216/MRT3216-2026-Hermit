// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.vision;

import static edu.wpi.first.units.Units.Degrees;
import static edu.wpi.first.units.Units.Meters;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import frc.robot.constants.FieldConstants;

/**
 * PhotonVision constants for Hermit.
 *
 * <p>Camera exposure and resolution are set in the PhotonVision web UI, not here.
 */
public final class VisionConstants {
    private VisionConstants() {}

    /** Set false to build Hermit without vision (for example, with no coprocessor on the robot). */
    public static final boolean kVisionEnabled = true;

    public static final AprilTagFieldLayout aprilTagLayout = FieldConstants.aprilTagLayout;

    /** Camera name, must match the name configured on the coprocessor (from the 2024 code). */
    public static final String cameraRightName = "MRT3216-RightCam";

    /**
     * Robot-to-camera transform.
     *
     * <p>TODO(verify on robot): taken from the 2024 code and rotated 180 degrees to match the 2025
     * front (front-left module on CAN 3/4/5). The 2024 code also passed degrees where WPILib expects
     * radians, so these angles are a best reading of intent: camera on the front-right corner,
     * tilted up 35 degrees, facing 35 degrees to the right of forward.
     */
    public static final Transform3d robotToCameraRight =
            new Transform3d(
                    Meters.of(0.305),
                    Meters.of(-0.241),
                    Meters.of(0.254),
                    new Rotation3d(Degrees.of(0), Degrees.of(-35), Degrees.of(-35)));

    // Basic filtering thresholds
    public static final double maxAmbiguity = 0.3;
    public static final double maxZError = 0.75;

    // Standard deviation baselines, for 1 meter distance and 1 tag
    // (Adjusted automatically based on distance and # of tags)
    public static final double linearStdDevBaseline = 0.02; // Meters
    public static final double angularStdDevBaseline = 0.06; // Radians

    // Standard deviation multipliers for each camera
    public static final double[] cameraStdDevFactors = new double[] {1.0};

    // Multipliers to apply for MegaTag 2 observations (unused with PhotonVision, kept for parity)
    public static final double linearStdDevMegatag2Factor = 0.5;
    public static final double angularStdDevMegatag2Factor = Double.POSITIVE_INFINITY;
}
