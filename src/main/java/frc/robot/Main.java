// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import org.wpilib.framework.RobotBase;

/** Robot entry point. Do not add anything here: put setup in {@link Robot} instead. */
public final class Main {
    private Main() {}

    public static void main(String... args) {
        // Beta branch: not reviewed or tried on a robot yet. docs/wpilib-beta.md says what has to happen
        // before this check goes away.
        if (RobotBase.isReal()) {
            throw new IllegalStateException("The WPILib beta branch is for simulation only.");
        }
        RobotBase.startRobot(Robot::new);
    }
}
