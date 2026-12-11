// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import java.util.ArrayList;
import java.util.List;

/**
 * Log keys the robot must write while it runs. {@link RobotSimTest} fails when one is missing. A new
 * mechanism adds its keys here, in the same pull request that adds the mechanism.
 *
 * <p>Raw AdvantageKit keys: outputs are under {@code /RealOutputs/}, inputs under the name given to
 * {@code Logger.processInputs}.
 */
final class RequiredLogKeys {
    private RequiredLogKeys() {}

    /** Keys the drive writes. */
    static final List<String> DRIVE =
            List.of(
                    "/RealOutputs/Odometry/Robot",
                    "/RealOutputs/SwerveStates/Measured",
                    "/RealOutputs/SwerveChassisVelocities/Measured",
                    "/Drive/Gyro/Connected",
                    "/Drive/Gyro/YawPosition");

    /** Inputs of each of the four drive modules. */
    static List<String> driveModules() {
        List<String> keys = new ArrayList<>();
        for (int i = 0; i < 4; i++) {
            keys.add("/Drive/Module" + i + "/DriveConnected");
            keys.add("/Drive/Module" + i + "/DrivePositionRad");
            keys.add("/Drive/Module" + i + "/TurnPosition");
        }
        return keys;
    }

    /** Vision outputs written every loop, whatever the cameras see (Lib's {@code Vision.periodic}). */
    static final List<String> VISION_SUMMARY =
            List.of(
                    "/RealOutputs/Vision/Summary/TagPoses",
                    "/RealOutputs/Vision/Summary/Accepted",
                    "/RealOutputs/Vision/Summary/Rejected",
                    "/RealOutputs/Vision/Summary/FusedCount",
                    "/RealOutputs/Vision/Summary/PrecisionMode");

    /** Inputs and per-camera outputs of each camera. */
    static List<String> cameras(int cameraCount) {
        List<String> keys = new ArrayList<>();
        for (int i = 0; i < cameraCount; i++) {
            keys.add("/Vision/Camera" + i + "/Connected");
            keys.add("/RealOutputs/Vision/Camera" + i + "/Accepted");
            keys.add("/RealOutputs/Vision/Camera" + i + "/Rejected");
        }
        return keys;
    }

    /** Everything required for a robot with the given number of cameras. */
    static List<String> all(int cameraCount) {
        List<String> keys = new ArrayList<>(DRIVE);
        keys.addAll(driveModules());
        keys.addAll(VISION_SUMMARY);
        keys.addAll(cameras(cameraCount));
        return keys;
    }
}
