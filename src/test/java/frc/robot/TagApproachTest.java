// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;

class TagApproachTest {
    private static final double EPS = 1e-9;

    private static Field field(FieldTag... tags) {
        return new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of(tags));
    }

    @Test
    void choosesNearestTagAndFacesItFromOneMeterAway() {
        Field field = field(
                new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO)),
                new FieldTag(2, new Pose3d(3.0, 4.0, 0.5, Rotation3d.ZERO)));
        Pose2d target = TagApproach.poseInFrontOfNearestTag(
                field, new Pose2d(5.0, 4.0, Rotation2d.ZERO), 4.0, 1.0).orElseThrow();
        assertEquals(4.0, target.getX(), EPS);
        assertEquals(4.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().minus(Rotation2d.PI).getRadians(), EPS);
    }

    @Test
    void returnsNoTargetWhenNoTagIsInRange() {
        Field field = field(new FieldTag(1, new Pose3d(8.0, 4.0, 0.5, Rotation3d.ZERO)));
        assertTrue(TagApproach.poseInFrontOfNearestTag(field, Pose2d.ZERO, 4.0, 1.0).isEmpty());
        assertTrue(TagApproach.poseInFrontOfNearestTag(field(), Pose2d.ZERO, 4.0, 1.0).isEmpty());
    }

    @Test
    void returnsNoTargetWhenApproachWouldLeaveField() {
        Field field = field(new FieldTag(1, new Pose3d(15.5, 4.0, 0.5, Rotation3d.ZERO)));
        assertTrue(TagApproach.poseInFrontOfNearestTag(
                field, new Pose2d(14.0, 4.0, Rotation2d.ZERO), 4.0, 1.0).isEmpty());
    }
}
