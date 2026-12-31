// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.VisionConstants;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.command3.Command;
import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.Trigger;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/** The field transition: practice map loaded, then the robot connects to a real field. */
class TagMapInterlockTest {
    private static final TagMap PRACTICE =
            TagMap.load(
                    "practice-example.json",
                    Path.of("src/main/deploy"),
                    VisionConstants.FIELD,
                    "official");
    private static final TagMap OFFICIAL =
            new TagMap(VisionConstants.FIELD, "official", false, Optional.empty());

    private static final class FakeDrive implements VisionConsumer {
        final List<Double> timestamps = new ArrayList<>();

        @Override
        public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            timestamps.add(timestamp);
        }

        @Override
        public Rotation2d getRotation() {
            return Rotation2d.ZERO;
        }

        @Override
        public double yawRateRadPerSec() {
            return 0.0;
        }
    }

    @Test
    void practiceMapOnARealFieldStopsFusionAndDriveToTag() {
        assertTrue(PRACTICE.practice(), () -> PRACTICE.loadError().orElse(""));
        AtomicBoolean fms = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        FakeDrive drive = new FakeDrive();
        VisionConsumer gated = TagMap.gate(drive, interlock::blocked);
        Matrix<N3, N1> stdDevs = VecBuilder.fill(0.1, 0.1, 1.0);

        // Practice field: both paths use the practice map.
        gated.addVisionMeasurement(new Pose2d(), 1.0, stdDevs);
        assertSame(PRACTICE.field(), interlock.fieldForDriving().orElseThrow());

        // Connected to a real field: fusion stops and drive-to-tag has no target.
        fms.set(true);
        gated.addVisionMeasurement(new Pose2d(), 2.0, stdDevs);
        assertTrue(interlock.fieldForDriving().isEmpty());

        // Field connection drops mid-match: both stay off until the code restarts.
        fms.set(false);
        gated.addVisionMeasurement(new Pose2d(), 3.0, stdDevs);
        assertTrue(interlock.blocked());
        assertTrue(interlock.fieldForDriving().isEmpty());

        assertEquals(List.of(1.0), drive.timestamps);
    }

    @AfterEach
    void clearScheduler() {
        Scheduler.getDefault().cancelAll();
        Scheduler.getDefault().getDefaultEventLoop().clear();
    }

    @Test
    void heldDriveToTagIsCancelledWhenTheFieldConnects() {
        assertTrue(HAL.initialize());
        Scheduler scheduler = Scheduler.getDefault();
        AtomicBoolean fms = new AtomicBoolean(false);
        AtomicBoolean xHeld = new AtomicBoolean(false);
        TagMapInterlock interlock = new TagMapInterlock(PRACTICE, fms::get);
        // Stands in for DriveToPose, bound the same way RobotContainer binds the X button.
        Command driveToTag = Command.noRequirements(Coroutine::park).named("Drive To Tag");
        interlock.guard(new Trigger(xHeld::get)).whileTrue(driveToTag);

        scheduler.run();
        xHeld.set(true);
        scheduler.run();
        assertTrue(scheduler.isRunning(driveToTag), "X held on the practice field drives to the tag");

        fms.set(true);
        scheduler.run();
        assertFalse(scheduler.isRunning(driveToTag), "cancelled while X is still held");

        fms.set(false);
        scheduler.run();
        assertFalse(scheduler.isRunning(driveToTag), "stays off after the field connection drops");

        xHeld.set(false);
        scheduler.run();
        xHeld.set(true);
        scheduler.run();
        assertFalse(scheduler.isRunning(driveToTag), "a fresh press cannot start it again");
    }

    @Test
    void failedPracticeMapBlocksBothPathsOffTheFieldToo() {
        TagMap failed =
                TagMap.load(
                        "does-not-exist.json",
                        Path.of("src/main/deploy"),
                        VisionConstants.FIELD,
                        "official");
        TagMapInterlock interlock = new TagMapInterlock(failed, () -> false);
        FakeDrive drive = new FakeDrive();
        TagMap.gate(drive, interlock::blocked)
                .addVisionMeasurement(new Pose2d(), 1.0, VecBuilder.fill(0.1, 0.1, 1.0));
        assertTrue(drive.timestamps.isEmpty());
        assertTrue(interlock.fieldForDriving().isEmpty());
    }

    @Test
    void officialMapIsNeverBlocked() {
        AtomicBoolean fms = new AtomicBoolean(true);
        TagMapInterlock interlock = new TagMapInterlock(OFFICIAL, fms::get);
        assertFalse(interlock.blocked());
        assertSame(OFFICIAL.field(), interlock.fieldForDriving().orElseThrow());
    }
}
