// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import org.wpilib.framework.RobotBase;

/** Robot entry point. Do not add anything here: put setup in {@link Robot} instead. */
public final class Main {
    private Main() {}

    public static void main(String... args) {
        // TRIAL branch: alpha 7 keeps v3 commands running while the robot is disabled.
        if (RobotBase.isReal()) {
            throw new IllegalStateException("The Commands v3 trial is for simulation only.");
        }
        RobotBase.startRobot(Robot::new);
    }
}
