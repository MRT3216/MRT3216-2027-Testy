// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.constants;

import org.mrt3216.lib.auto.DriveToPose;

/** Testy's starting limits for normal teleop turning and the X-button tag approach. */
public final class TeleopTuning {
    private TeleopTuning() {}

    private static final double TURN_RATE_FRACTION = 0.50;

    /**
     * Compresses the rotation stick above its deadband so Lib requests half the original turn rate.
     * Lib applies the deadband and then squares the result, so scale the distance from the deadband
     * by the square root to keep the same response curve and deadband.
     */
    public static double scaleTurnStick(double stick, double deadband) {
        double magnitude = Math.abs(stick);
        if (magnitude <= deadband) {
            return stick;
        }
        double scaled = deadband + (magnitude - deadband) * Math.sqrt(TURN_RATE_FRACTION);
        return Math.copySign(scaled, stick);
    }

    /** The X button drives to this distance in front of the chosen tag. */
    public static final double TAG_APPROACH_DISTANCE_METERS = 1.0;

    /** The X button does nothing when no tag is within this distance to the robot. */
    public static final double MAX_TAG_DISTANCE_METERS = 4.0;

    /** The X button does nothing when no camera has confirmed the robot's position for this long. */
    public static final double MAX_VISION_AGE_SECS = 1.0;

    /**
     * A vision pose confirms the robot's position when the estimate, just after using it, is within
     * this distance. Starting value: tune it on the robot. It must allow for how far the robot
     * travels in one camera latency.
     */
    public static final double MAX_VISION_DISAGREEMENT_METERS = 0.5;

    /**
     * When the estimate moves further than this in one loop without a vision pose, the pose was
     * reset and a camera must confirm it again. Full speed is about 0.1 m per 20 ms loop; a slow
     * loop that trips this only makes X wait for the next vision pose.
     */
    public static final double MAX_POSE_STEP_METERS = 0.25;

    /**
     * Robot length and width with bumpers, for the X-button field-boundary check. Same as
     * {@code robotLength}/{@code robotWidth} in {@code deploy/pathplanner/settings.json}; confirm on
     * the first SystemCore day (#28).
     */
    public static final double ROBOT_LENGTH_WITH_BUMPERS_METERS = 0.84;

    public static final double ROBOT_WIDTH_WITH_BUMPERS_METERS = 0.84;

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
