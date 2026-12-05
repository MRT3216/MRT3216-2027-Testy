// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.VisionConstants;
import java.util.HashSet;
import java.util.Set;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.CameraConfig;

class VisionConstantsTest {
    @Test
    void testyHasTwoToFourPhotonVisionCameras() {
        int count = VisionConstants.PHOTON_CAMERAS.size();
        assertTrue(count >= 2 && count <= 4, "Testy runs 2 to 4 PhotonVision cameras, found " + count);
    }

    @Test
    void cameraNamesAreUnique() {
        Set<String> names = new HashSet<>();
        for (CameraConfig camera : VisionConstants.allCameras()) {
            assertTrue(names.add(camera.name()), "Duplicate camera name " + camera.name());
        }
    }

    @Test
    void camerasAreMountedOnTheRobot() {
        // Every mount within half a meter of the robot center and above the floor: catches inches
        // entered as meters.
        for (CameraConfig camera : VisionConstants.allCameras()) {
            var mount = camera.robotToCamera().getTranslation();
            assertTrue(Math.hypot(mount.getX(), mount.getY()) < 0.5, camera.name() + " mount too far out");
            assertTrue(mount.getZ() > 0.0 && mount.getZ() < 1.2, camera.name() + " mount height");
        }
    }

    @Test
    void limelightStartsLogOnly() {
        assertTrue(VisionConstants.LIMELIGHT.logOnly());
        assertEquals(
                VisionConstants.PHOTON_CAMERAS.size() + (VisionConstants.LIMELIGHT_ENABLED ? 1 : 0),
                VisionConstants.allCameras().size());
    }
}
