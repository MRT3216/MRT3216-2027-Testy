// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import org.wpilib.util.Alert;

/**
 * Warns when this code runs on a controller other than Testy's, so Testy's drive constants never
 * quietly run on another robot. It only raises an alert: the robot still runs (fail open).
 */
public final class RobotIdentity {
    private RobotIdentity() {}

    /** The result of comparing the controller's serial number with the expected one. */
    public enum Status {
        /** The serial matches {@link Constants#EXPECTED_SERIAL}. */
        MATCH,
        /** No expected serial is recorded yet. */
        NOT_SET,
        /** The controller reported no serial number. */
        UNKNOWN_SERIAL,
        /** The serial differs: this is probably another robot. */
        MISMATCH
    }

    // Built on first use, so unit tests of check() never load the alert system.
    private static Alert wrongRobotAlert;
    private static Alert serialNotSetAlert;

    /** Compares serial numbers, ignoring case and surrounding spaces. */
    public static Status check(String expected, String actual) {
        String want = expected == null ? "" : expected.trim();
        String have = actual == null ? "" : actual.trim();
        if (want.isEmpty()) {
            return Status.NOT_SET;
        }
        if (have.isEmpty()) {
            return Status.UNKNOWN_SERIAL;
        }
        return want.equalsIgnoreCase(have) ? Status.MATCH : Status.MISMATCH;
    }

    /** Checks {@code actualSerial} against {@link Constants#EXPECTED_SERIAL} and sets the alerts. */
    public static Status checkAndAlert(String actualSerial) {
        Status status = check(Constants.EXPECTED_SERIAL, actualSerial);
        if (wrongRobotAlert == null) {
            wrongRobotAlert = new Alert("RobotIdentity/WrongRobot", "", Alert.Level.HIGH);
            serialNotSetAlert = new Alert("RobotIdentity/SerialNotSet", "", Alert.Level.LOW);
        }
        wrongRobotAlert.setText(
                "Wrong robot? This code is Testy's (serial "
                        + Constants.EXPECTED_SERIAL
                        + ") but this controller is serial "
                        + actualSerial
                        + ". Drive constants may not fit this robot.");
        wrongRobotAlert.set(status == Status.MISMATCH);
        serialNotSetAlert.setText(
                "Testy's serial is not recorded: copy RobotSerial from this run's log metadata"
                        + " into Constants.EXPECTED_SERIAL so the wrong-robot check can run.");
        serialNotSetAlert.set(status == Status.NOT_SET);
        return status;
    }
}
