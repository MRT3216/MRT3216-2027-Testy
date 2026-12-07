// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;
import org.wpilib.hardware.hal.HAL;

/**
 * Builds the whole robot the way {@code Robot} does in simulation (6328 runs the same check). A
 * subsystem that throws in its constructor, two commands that need the same subsystem in a bad
 * way, or a missing deploy file then fails the build instead of the robot at power-on.
 *
 * <p>One test only: PathPlanner's AutoBuilder can be configured once per JVM.
 */
class RobotContainerTest {
    @Test
    void robotContainerBuildsInSimulation() {
        assertTrue(HAL.initialize());
        RobotContainer container = new RobotContainer();
        container.getAutonomousCommand(); // reads the chooser; null when nothing is selected
        container.periodic();
    }
}
