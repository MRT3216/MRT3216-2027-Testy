// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import com.pathplanner.lib.config.RobotConfig;
import frc.robot.constants.DriveConstants;
import org.junit.jupiter.api.Test;

/** Guard against updating the robot model in code without updating PathPlanner's GUI settings. */
class PathPlannerRobotModelTest {
    @Test
    void pathPlannerMassAndInertiaMatchDriveConstants() throws Exception {
        RobotConfig pathPlanner = RobotConfig.fromGUISettings();
        assertEquals(DriveConstants.ROBOT_MASS_KG, pathPlanner.massKG, 1e-9,
                "Update robotMass in pathplanner/settings.json when changing ROBOT_MASS_KG");
        assertEquals(DriveConstants.ROBOT_MOI, pathPlanner.MOI, 1e-9,
                "Update robotMOI in pathplanner/settings.json when changing ROBOT_MOI");
    }
}
