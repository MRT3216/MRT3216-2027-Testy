// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.vision.TagMap;
import frc.robot.vision.TagMapInterlock;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.concurrent.atomic.AtomicReference;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.simulation.DriverStationSim;

class TagApproachTest {
    private static final double EPS = 1e-9;
    private static final double SIZE = 0.84;

    private static Field field(FieldTag... tags) {
        return new Field("Test", "2027", "Test", null, 16.0, 8.0, "FRC", List.of(tags));
    }

    private static Optional<Pose2d> target(Field field, Pose2d robot) {
        return TagApproach.poseInFrontOfNearestTag(field, robot, 4.0, 1.0, SIZE, SIZE);
    }

    @Test
    void choosesNearestTagAndFacesItFromOneMeterAway() {
        Field field = field(
                // Both tags face the robot (tag 1 looks toward -X), so only distance decides.
                new FieldTag(1, new Pose3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI))),
                new FieldTag(2, new Pose3d(-5.0, 0.0, 0.5, Rotation3d.ZERO)));
        Pose2d target = target(field, new Pose2d(-3.0, 0.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(-4.0, target.getX(), EPS);
        assertEquals(0.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().minus(Rotation2d.PI).getRadians(), EPS);
    }

    @Test
    void returnsNoTargetWhenNoTagIsInRange() {
        // The tag looks toward the robot (-X), so only the 4 m range rules it out.
        Field field = field(new FieldTag(1, new Pose3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI))));
        assertTrue(target(field, new Pose2d(-8.0, -4.0, Rotation2d.ZERO)).isEmpty());
        assertTrue(target(field(), new Pose2d(-8.0, -4.0, Rotation2d.ZERO)).isEmpty());
    }

    @Test
    void returnsNoTargetWhenApproachWouldLeaveField() {
        Field field = field(new FieldTag(1, new Pose3d(7.5, 0.0, 0.5, Rotation3d.ZERO)));
        // On the side the tag faces, so only the field boundary rules the target out.
        assertTrue(target(field, new Pose2d(7.8, 0.0, Rotation2d.ZERO)).isEmpty());
    }

    @Test
    void returnsNoTargetWhenTheBumpersWouldCrossTheBoundary() {
        // The robot's center (7.95, 0) is on the 16 m field, but its back bumper would be at 8.37.
        Field field = field(new FieldTag(1, new Pose3d(6.95, 0.0, 0.5, Rotation3d.ZERO)));
        assertTrue(target(field, new Pose2d(7.3, 0.0, Rotation2d.ZERO)).isEmpty());

        // With room for the whole footprint (back bumper at 7.92) the target is accepted.
        Field roomy = field(new FieldTag(1, new Pose3d(6.5, 0.0, 0.5, Rotation3d.ZERO)));
        Pose2d roomyTarget = target(roomy, new Pose2d(7.3, 0.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(7.5, roomyTarget.getX(), EPS);
    }

    @Test
    void skipsTagFacingAway() {
        // The robot is 1 m behind tag 1, which faces +X. Driving to its front would cross the element.
        FieldTag facingAway = new FieldTag(1, new Pose3d(-2.0, 0.0, 0.5, Rotation3d.ZERO));
        Pose2d robot = new Pose2d(-3.0, 0.0, Rotation2d.ZERO);
        assertTrue(target(field(facingAway), robot).isEmpty());

        // Tag 2 is further away (2 m) but faces the robot, so it is chosen instead.
        FieldTag facingRobot =
                new FieldTag(2, new Pose3d(-1.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI)));
        Pose2d target = target(field(facingAway, facingRobot), robot).orElseThrow();
        assertEquals(-2.0, target.getX(), EPS);
        assertEquals(0.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().getRadians(), EPS);
    }

    @Test
    void skipsTagFacingAwayAlongTheFieldWidth() {
        // Same check for a tag that faces +Y, so the tag's yaw matters and not only field X.
        FieldTag tag =
                new FieldTag(1, new Pose3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI / 2.0)));
        assertTrue(target(field(tag), new Pose2d(0.5, -1.0, Rotation2d.ZERO)).isEmpty());

        Pose2d target = target(field(tag), new Pose2d(-0.5, 2.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(0.0, target.getX(), EPS);
        assertEquals(1.0, target.getY(), EPS);
    }

    @Test
    void skipsTagWhenTheRobotIsLevelWithItsFace() {
        // Exactly alongside the tag is not in front of it. Rotating by the tag's yaw leaves a tiny
        // roundoff error, which must not count as in front, on either side or for any facing.
        for (int yawDegrees = 0; yawDegrees < 360; yawDegrees += 45) {
            Rotation2d yaw = Rotation2d.fromDegrees(yawDegrees);
            Pose3d tagPose = new Pose3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, yaw.getRadians()));
            Field field = field(new FieldTag(1, tagPose));
            for (double side : new double[] {-0.5, 0.5}) {
                Pose2d robot =
                        new Pose2d(
                                -side * yaw.getSin(), side * yaw.getCos(), Rotation2d.ZERO);
                assertTrue(target(field, robot).isEmpty(), "yaw " + yawDegrees + ", side " + side);
            }
        }
        // The same case with the robot's position typed in, not computed from the yaw.
        FieldTag facingPlusY =
                new FieldTag(1, new Pose3d(0.0, 0.0, 0.5, new Rotation3d(0.0, 0.0, Math.PI / 2.0)));
        assertTrue(target(field(facingPlusY), new Pose2d(0.5, 0.0, Rotation2d.ZERO)).isEmpty());
        assertTrue(target(field(facingPlusY), new Pose2d(-0.5, 0.0, Rotation2d.ZERO)).isEmpty());
    }

    @Test
    void frontTargetUnchanged() {
        // In front of the tag and off to one side: still 1 m straight out from the tag, facing it.
        Field field = field(new FieldTag(1, new Pose3d(-2.0, 0.0, 0.5, Rotation3d.ZERO)));
        Pose2d target = target(field, new Pose2d(0.0, 1.0, Rotation2d.ZERO)).orElseThrow();
        assertEquals(-1.0, target.getX(), EPS);
        assertEquals(0.0, target.getY(), EPS);
        assertEquals(0.0, target.getRotation().minus(Rotation2d.PI).getRadians(), EPS);
    }

    @Test
    void footprintCheckUsesTheTargetHeading() {
        Field field = field();
        // 0.5 m from the side wall: fits facing along the wall (half width 0.42), not across it.
        assertTrue(TagApproach.footprintInsideField(
                field, new Pose2d(0.0, -3.5, Rotation2d.ZERO), 1.2, 0.84));
        assertFalse(TagApproach.footprintInsideField(
                field, new Pose2d(0.0, -3.5, Rotation2d.fromDegrees(90.0)), 1.2, 0.84));
    }

    // X-button binding, run through the command scheduler the way RobotContainer binds it.

    private static final TagMap PRACTICE =
            TagMap.load(
                    "practice-example.json",
                    Path.of("src/main/deploy"),
                    frc.robot.constants.VisionConstants.FIELD,
                    "official");

    private static final class FakeDrive implements Mechanism {}

    private final AtomicBoolean xHeld = new AtomicBoolean(false);
    private final AtomicBoolean fms = new AtomicBoolean(false);
    private final AtomicInteger targetCalls = new AtomicInteger();
    private final AtomicReference<Optional<Pose2d>> nextTarget = new AtomicReference<>(Optional.empty());
    private final List<Pose2d> driveTargets = new ArrayList<>();
    private FakeDrive drive;
    private Command teleop;

    private Scheduler bind() {
        assertTrue(HAL.initialize());
        RobotState.clearUserProgramStarted(); // bound before the program starts, as on the robot
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        Scheduler scheduler = Scheduler.getDefault();
        drive = new FakeDrive();
        teleop = drive.idle();
        drive.setDefaultCommand(teleop);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        interlock
                .guard(new Trigger(xHeld::get))
                .whileTrue(
                        TagApproach.latchedApproach(
                                () -> {
                                    targetCalls.incrementAndGet();
                                    return nextTarget.get();
                                },
                                target ->
                                        drive.runRepeatedly(() -> driveTargets.add(target)).named("Approach")));
        RobotState.observeUserProgramStarting(); // until then the robot mode reads as UNKNOWN
        scheduler.run();
        assertTrue(scheduler.isRunning(teleop), "teleop drive runs by default");
        return scheduler;
    }

    @AfterEach
    void clearScheduler() {
        Scheduler.getDefault().cancelAll();
        Scheduler.getDefault().getDefaultEventLoop().clear();
        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
    }

    @Test
    void noValidTargetLeavesTheTeleopDriveRunning() {
        Scheduler scheduler = bind();
        xHeld.set(true);
        scheduler.run();
        scheduler.run();
        assertEquals(1, targetCalls.get());
        assertTrue(scheduler.isRunning(teleop), "X with no tag in range does not take the drive");
        assertTrue(driveTargets.isEmpty());
    }

    @Test
    void heldXDrivesToTheTargetChosenAtThePressThenReleasesTheDrive() {
        Scheduler scheduler = bind();
        Pose2d first = new Pose2d(4.0, 4.0, Rotation2d.PI);
        nextTarget.set(Optional.of(first));
        xHeld.set(true);
        scheduler.run();
        nextTarget.set(Optional.of(new Pose2d(9.0, 2.0, Rotation2d.ZERO)));
        for (int i = 0; i < 5; i++) {
            scheduler.run();
        }
        assertEquals(1, targetCalls.get(), "the target is chosen once per press");
        assertFalse(scheduler.isRunning(teleop), "the approach has the drive");
        assertFalse(driveTargets.isEmpty());
        assertTrue(driveTargets.stream().allMatch(first::equals), "the target stays fixed while held");

        xHeld.set(false);
        scheduler.run();
        scheduler.run();
        assertTrue(scheduler.isRunning(teleop), "releasing X gives the drive back to teleop");
        int afterRelease = driveTargets.size();
        scheduler.run();
        assertEquals(afterRelease, driveTargets.size(), "the approach stopped");
    }

    @Test
    void trippingTheTagMapInterlockCancelsAHeldApproach() {
        assertTrue(PRACTICE.practice(), () -> PRACTICE.loadError().orElse(""));
        Scheduler scheduler = bind();
        nextTarget.set(Optional.of(new Pose2d(4.0, 4.0, Rotation2d.PI)));
        xHeld.set(true);
        scheduler.run();
        scheduler.run();
        assertFalse(scheduler.isRunning(teleop));

        fms.set(true);
        scheduler.run();
        scheduler.run();
        assertTrue(scheduler.isRunning(teleop), "the interlock cancels the approach while X is held");
        int afterTrip = driveTargets.size();
        scheduler.run();
        assertEquals(afterTrip, driveTargets.size());
    }
}
