// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.constants;

import org.mrt3216.lib.auto.DriveToPose;

/** Testy's starting limits for the X-button drive to an AprilTag. */
public final class TeleopTuning {
    private TeleopTuning() {}

    /** The X button drives to this distance in front of the chosen tag. */
    public static final double TAG_APPROACH_DISTANCE_METERS = 1.0;

    /** The X button does nothing when no tag is within this distance to the robot. */
    public static final double MAX_TAG_DISTANCE_METERS = 4.0;

    /** Speed limit for the drive to a tag. */
    public static final double TAG_APPROACH_MAX_VELOCITY = 1.0;

    /** Acceleration limit for the drive to a tag. */
    public static final double TAG_APPROACH_MAX_ACCELERATION = 1.5;

    /** Lib's DriveToPose defaults with the lower speed and acceleration limits above. */
    public static DriveToPose.Config tagApproachConfig() {
        DriveToPose.Config d = DriveToPose.Config.defaults();
        return new DriveToPose.Config(
                d.driveKp(),
                d.driveKd(),
                TAG_APPROACH_MAX_VELOCITY,
                TAG_APPROACH_MAX_ACCELERATION,
                d.thetaKp(),
                d.thetaKd(),
                d.thetaMaxVelocity(),
                d.thetaMaxAcceleration(),
                d.positionToleranceMeters(),
                d.angleToleranceRad(),
                d.ffMinRadiusMeters(),
                d.ffMaxRadiusMeters(),
                d.thetaFfMinErrorRad(),
                d.thetaFfMaxErrorRad());
    }
}
