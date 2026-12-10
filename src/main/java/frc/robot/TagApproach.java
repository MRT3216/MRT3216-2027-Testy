// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import java.util.Optional;
import org.mrt3216.lib.util.GeometryUtil;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;

/** Chooses the spot in front of the nearest AprilTag, once, for the X-button drive. */
final class TagApproach {
    private TagApproach() {}

    /**
     * The pose {@code approachDistanceMeters} in front of the tag nearest to the robot, facing it.
     *
     * @param field the field layout
     * @param robot the robot's current pose
     * @param maxTagDistanceMeters ignore tags further than this from the robot
     * @param approachDistanceMeters how far in front of the tag to stop
     * @return the pose, or empty when no tag is within range or the target is outside the field
     */
    static Optional<Pose2d> poseInFrontOfNearestTag(
            Field field, Pose2d robot, double maxTagDistanceMeters, double approachDistanceMeters) {
        FieldTag nearest = null;
        double nearestDistance = Double.POSITIVE_INFINITY;
        for (FieldTag tag : field.getTags()) {
            double distance =
                    tag.getPose().toPose2d().getTranslation().getDistance(robot.getTranslation());
            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearest = tag;
            }
        }
        if (nearest == null || nearestDistance > maxTagDistanceMeters) {
            return Optional.empty();
        }
        Pose2d target = GeometryUtil.poseInFrontOfTag(nearest.getPose(), approachDistanceMeters, 0.0);
        if (target.getX() < 0.0 || target.getX() > field.getFieldLength()
                || target.getY() < 0.0 || target.getY() > field.getFieldWidth()) {
            return Optional.empty();
        }
        return Optional.of(target);
    }
}
