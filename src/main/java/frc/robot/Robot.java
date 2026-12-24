// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.mrt3216.lib.robot.BuildInfo;
import org.mrt3216.lib.robot.MrtRobot;
import org.mrt3216.lib.robot.RobotBody;
import org.mrt3216.lib.robot.RobotSetup;

/**
 * Testy's robot. Start-up (AdvantageKit logging, metadata, wrong-robot check, command logging, loop
 * timing, low-battery alert) and the mode lifecycle live in Lib's {@link MrtRobot}; this class only
 * says which robot this is and builds the {@link RobotContainer}.
 */
public class Robot extends MrtRobot {
    public Robot() {
        // Scratch trial for issue 104, not for main: also write a log file in simulation when TRIAL_LOG is set.
        if (System.getenv("TRIAL_LOG") != null) {
            Logger.addDataReceiver(new WPILOGWriter(System.getenv("TRIAL_LOG")));
        }
        super(
                new RobotSetup(
                        "Testy",
                        Constants.currentMode,
                        Constants.tuningMode,
                        Constants.EXPECTED_SERIAL,
                        new BuildInfo(
                                BuildConstants.MAVEN_NAME,
                                BuildConstants.BUILD_DATE,
                                BuildConstants.GIT_SHA,
                                BuildConstants.GIT_DATE,
                                BuildConstants.GIT_BRANCH,
                                BuildConstants.DIRTY)));
    }

    @Override
    protected RobotBody createBody() {
        return new RobotContainer();
    }
}
