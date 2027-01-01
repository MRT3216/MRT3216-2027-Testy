// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Optional;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

class VisionConfirmationTest {
    private static final double MAX_AGE = 1.0;
    private static final double MAX_DISAGREEMENT = 0.5;
    private static final double MAX_HEADING_ERROR = Math.toRadians(10.0);
    private static final Matrix<N3, N1> STD_DEVS = VecBuilder.fill(0.1, 0.1, Double.POSITIVE_INFINITY);

    /** Like the pose estimator: each vision pose moves the estimate only part of the way to it. */
    private static final class FakeDrive implements VisionConsumer {
        Pose2d estimate = Pose2d.ZERO;
        double gain = 0.5;
        /** False from a reset until the next odometry update, as in the pose estimator. */
        boolean hasHistory = true;

        /** The heading at a frame's capture time, when it differs from the current one. */
        Optional<Rotation2d> headingAtCapture = Optional.empty();

        void reset(Pose2d pose) {
            estimate = pose;
            hasHistory = false;
        }

        @Override
        public void addVisionMeasurement(Pose2d pose, double timestamp, Matrix<N3, N1> stdDevs) {
            estimate =
                    new Pose2d(
                            estimate.getX() + gain * (pose.getX() - estimate.getX()),
                            estimate.getY() + gain * (pose.getY() - estimate.getY()),
                            estimate.getRotation());
        }

        @Override
        public Rotation2d getRotation() {
            return estimate.getRotation();
        }

        @Override
        public Optional<Rotation2d> headingAt(double timestamp) {
            return hasHistory ? headingAtCapture.or(() -> Optional.of(getRotation())) : Optional.empty();
        }
    }

    private final FakeDrive drive = new FakeDrive();
    private final VisionConfirmation confirmation = 
            new VisionConfirmation(
                    drive, () -> drive.estimate, MAX_AGE, MAX_DISAGREEMENT, MAX_HEADING_ERROR);
    private final VisionConsumer watched = confirmation.watchedDrive();

    private static Pose2d at(double x, double y) {
        return new Pose2d(x, y, Rotation2d.ZERO);
    }

    @Test
    void neverSeenATagIsNotConfirmed() {
        assertFalse(confirmation.isConfirmed(0.0));
        assertFalse(confirmation.isConfirmed(100.0));
        assertTrue(Double.isNaN(confirmation.ageSecs(100.0)));
    }

    @Test
    void confirmedWhileFreshThenGoesStale() {
        drive.estimate = at(3.0, 2.0);
        watched.addVisionMeasurement(at(3.1, 2.0), 10.0, STD_DEVS);
        assertTrue(confirmation.isConfirmed(10.05));
        assertTrue(confirmation.isConfirmed(10.9));
        assertFalse(confirmation.isConfirmed(11.1), "cameras dropped: only odometry since 10 s");
        assertEquals(1.1, confirmation.ageSecs(11.1), 1e-9);

        watched.addVisionMeasurement(at(3.1, 2.0), 12.0, STD_DEVS);
        assertTrue(confirmation.isConfirmed(12.1), "a tag seen again confirms the pose again");
    }

    @Test
    void firstVisionPoseAfterARestartDoesNotConfirmAnEstimateStillFarFromIt() {
        // The estimate starts at (0, 0) and the robot is really at (6, 4), 7.2 m away. Each pose
        // halves the error: 3.6, 1.8, 0.9, then 0.45 m, which is within the limit.
        for (int i = 0; i < 3; i++) {
            watched.addVisionMeasurement(at(6.0, 4.0), 1.0 + 0.02 * i, STD_DEVS);
            assertFalse(confirmation.isConfirmed(1.1), "after vision pose " + (i + 1));
        }
        watched.addVisionMeasurement(at(6.0, 4.0), 1.06, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.1));
    }

    @Test
    void aViewRefusedForItsHeadingTakesTheConfirmationAway() {
        double[] refused = {Double.NEGATIVE_INFINITY};
        confirmation.refusalsFrom(() -> refused[0]);
        drive.estimate = at(3.0, 2.0);
        refused[0] = 9.0; // before the confirming view: says nothing about it
        watched.addVisionMeasurement(at(3.0, 2.0), 10.0, STD_DEVS);
        assertTrue(confirmation.isConfirmed(10.1));

        refused[0] = 10.2;
        assertFalse(confirmation.isConfirmed(10.3));
        assertTrue(Double.isNaN(confirmation.ageSecs(10.3)));

        watched.addVisionMeasurement(at(3.0, 2.0), 10.4, STD_DEVS);
        assertTrue(confirmation.isConfirmed(10.5), "a later view confirms again");
    }

    /** A loop, in the robot's order: the reset check, odometry (adds to the history), commands. */
    private void loop(double now, Runnable commands) {
        confirmation.checkForReset(now);
        drive.hasHistory = true;
        commands.run();
    }

    @Test
    void anyPoseResetThrowsTheConfirmationAway() {
        Pose2d start = at(3.0, 2.0);
        double time = 0.0;
        for (Pose2d reset :
                List.of(
                        at(8.0, 5.0), // an auto's starting pose
                        at(3.1, 2.0), // a small correction
                        new Pose2d(3.0, 2.0, Rotation2d.fromDegrees(5.0)), // heading only
                        start)) {
            drive.estimate = start;
            time += 10.0;
            double t = time;
            watched.addVisionMeasurement(start, t, STD_DEVS);
            loop(t + 0.01, () -> {});
            assertTrue(confirmation.isConfirmed(t + 0.01), "setup for " + reset);

            loop(t + 0.03, () -> drive.reset(reset));
            loop(t + 0.05, () -> {});
            assertFalse(confirmation.isConfirmed(t + 0.05), "reset to " + reset);
            loop(t + 0.07, () -> {});
            assertFalse(confirmation.isConfirmed(t + 0.07), "a loop later, reset to " + reset);
        }
    }

    @Test
    void aFrameCapturedBeforeAResetDoesNotConfirmTheNewPose() {
        watched.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        loop(1.01, () -> drive.reset(at(0.1, 0.0)));
        loop(1.03, () -> {});

        watched.addVisionMeasurement(at(0.0, 0.0), 1.005, STD_DEVS); // late, and it agrees
        assertFalse(confirmation.isConfirmed(1.04));

        watched.addVisionMeasurement(at(0.0, 0.0), 1.04, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.05), "captured after the reset");
    }

    @Test
    void aLargeCorrectionThatStillDisagreesThrowsTheConfirmationAway() {
        watched.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.01));
        // Moves the estimate 1 m, and it is still 1 m from what the camera saw.
        watched.addVisionMeasurement(at(2.0, 0.0), 1.02, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.03));
        // Then 0.5 m, which agrees again.
        watched.addVisionMeasurement(at(2.0, 0.0), 1.04, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.05));
    }

    @Test
    void aWrongHeadingIsNotConfirmedEvenWhenThePositionAgrees() {
        // The robot really faces 180 degrees, but its heading says 0 (started, or was reset, facing the
        // wrong way). X would drive away from the tag.
        Pose2d seen = new Pose2d(0.0, 0.0, Rotation2d.PI);
        watched.addVisionMeasurement(seen, 1.0, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.01));

        // The driver resets the heading to the right one.
        loop(1.02, () -> drive.reset(seen));
        loop(1.04, () -> {});
        watched.addVisionMeasurement(seen, 1.05, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.06));

        // The limit counts across the +-180 degree wrap: 5 degrees off is fine, 15 is not.
        watched.addVisionMeasurement(
                new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-175.0)), 1.07, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.08));
        watched.addVisionMeasurement(
                new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(-165.0)), 1.09, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.1));
    }

    @Test
    void theHeadingIsComparedAtTheTimeTheFrameWasCaptured() {
        // Turning: the robot faced 0 at capture and 20 degrees by the time the frame arrived.
        drive.headingAtCapture = Optional.of(Rotation2d.ZERO);
        drive.estimate = new Pose2d(0.0, 0.0, Rotation2d.fromDegrees(20.0));
        watched.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.05));
    }

    @Test
    void aLateFrameFromBeforeAResetThatMovesTheEstimateThrowsTheConfirmationAway() {
        loop(1.0, () -> drive.reset(at(5.0, 3.0)));
        loop(1.02, () -> {});
        watched.addVisionMeasurement(at(5.0, 3.0), 1.03, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.04));

        // A slower camera's frame from before the reset is still fused: the estimate moves 2.9 m.
        watched.addVisionMeasurement(at(0.0, 0.0), 0.99, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.05));
    }

    @Test
    void aNaNVisionPoseDoesNotConfirm() {
        watched.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        watched.addVisionMeasurement(at(Double.NaN, 0.0), 1.02, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.03));
    }

    @Test
    void drivingKeepsTheConfirmation() {
        watched.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        for (int i = 1; i <= 40; i++) {
            double x = 0.1 * i; // 5 m/s
            loop(1.0 + 0.02 * i, () -> drive.estimate = at(x, 0.0));
            assertTrue(confirmation.isConfirmed(1.0 + 0.02 * i));
        }
    }

    @Test
    void anOlderVisionPoseDoesNotMoveTheConfirmationBack() {
        watched.addVisionMeasurement(at(0.0, 0.0), 5.0, STD_DEVS);
        watched.addVisionMeasurement(at(0.0, 0.0), 4.5, STD_DEVS);
        assertEquals(0.2, confirmation.ageSecs(5.2), 1e-9);
    }

    @Test
    void posesDroppedByTheTagMapGateDoNotConfirm() {
        AtomicBoolean blocked = new AtomicBoolean(true);
        VisionConsumer gated = TagMap.gate(watched, blocked::get);
        gated.addVisionMeasurement(at(0.0, 0.0), 1.0, STD_DEVS);
        assertFalse(confirmation.isConfirmed(1.0));

        blocked.set(false);
        gated.addVisionMeasurement(at(0.0, 0.0), 1.1, STD_DEVS);
        assertTrue(confirmation.isConfirmed(1.1));
    }
}
