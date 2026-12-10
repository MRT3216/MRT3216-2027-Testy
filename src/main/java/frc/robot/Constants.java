// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.framework.RobotBase;

/** Robot-wide settings. Subsystem constants live in {@code frc.robot.constants}. */
public final class Constants {
    private Constants() {}

    /** Which mode to run in when not on a real robot. Set to REPLAY to replay a log. */
    public static final RobotMode simMode = RobotMode.SIM;

    /** The mode this run uses: REAL on the robot, otherwise {@link #simMode}. */
    public static final RobotMode currentMode = RobotBase.isReal() ? RobotMode.REAL : simMode;

    /**
     * Tuning mode publishes every {@code LoggedTunableNumber} to NetworkTables so values can be
     * changed live. Leave it off at competitions.
     */
    public static final boolean tuningMode = true;

    /**
     * Serial number of Testy's Systemcore, logged as {@code RobotSerial} metadata on every real run.
     * When this code starts on a controller with another serial (for example the competition robot),
     * Lib's {@code RobotIdentity} raises an alert. Empty means not recorded yet.
     */
    public static final String EXPECTED_SERIAL = "";
}
