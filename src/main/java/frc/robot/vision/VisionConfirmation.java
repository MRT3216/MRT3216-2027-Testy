// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import java.util.Optional;
import java.util.function.Supplier;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * Remembers when a camera last confirmed where the robot is, so a command that drives to a field
 * position can refuse to run on a pose that is only a guess: the (0, 0) the pose estimator starts
 * at, or wheel odometry that has drifted since the cameras last saw a tag.
 *
 * <p>A vision pose confirms the estimate when, right after it is fused, the estimate is within
 * {@code maxDisagreementMeters} of it. Being fused is not enough: each measurement only moves the
 * estimate part of the way, so just after a restart the estimate can still be meters off.
 *
 * <p>Setting the pose (an auto's starting pose, for example) throws the confirmation away, because
 * no camera has checked the new position. The drive does not announce a reset, so it is recognized
 * as the estimate moving more than {@code maxStepMeters} in one loop with no vision pose fused. Call
 * {@link #update()} every loop to catch it.
 */
public final class VisionConfirmation {
    private final Supplier<Pose2d> estimate;
    private final double maxAgeSecs;
    private final double maxDisagreementMeters;
    private final double maxStepMeters;
    /** Capture time of the newest vision pose that confirmed the estimate, NaN before the first. */
    private double lastConfirmedTimestamp = Double.NaN;
    /** The estimate when last looked at, to notice a reset. */
    private Translation2d lastEstimate;

    /**
     * @param estimate the drive's estimated pose
     * @param maxAgeSecs the estimate stops counting as confirmed this long after the last
     *     confirming vision pose was captured
     * @param maxDisagreementMeters how far the estimate may be from a vision pose just fused
     * @param maxStepMeters a bigger move of the estimate between two loops, with no vision pose
     *     fused, is a pose reset and not driving
     */
    public VisionConfirmation(
            Supplier<Pose2d> estimate,
            double maxAgeSecs,
            double maxDisagreementMeters,
            double maxStepMeters) {
        this.estimate = estimate;
        this.maxAgeSecs = maxAgeSecs;
        this.maxDisagreementMeters = maxDisagreementMeters;
        this.maxStepMeters = maxStepMeters;
        lastEstimate = estimate.get().getTranslation();
    }

    /**
     * Wraps the drive to watch the vision poses that reach it. Put this inside {@link TagMap#gate},
     * so poses the gate drops do not count.
     */
    public VisionConsumer watch(VisionConsumer drive) {
        return new VisionConsumer() {
            @Override
            public void addVisionMeasurement(
                    Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
                update(); // a reset since the last look must not hide in this correction
                drive.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
                lastEstimate = estimate.get().getTranslation();
                double disagreement = lastEstimate.getDistance(visionRobotPose.getTranslation());
                if (disagreement <= maxDisagreementMeters
                        && !(timestampSeconds <= lastConfirmedTimestamp)) {
                    lastConfirmedTimestamp = timestampSeconds;
                }
            }

            @Override
            public Rotation2d getRotation() {
                return drive.getRotation();
            }

            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return drive.headingAt(timestampSeconds);
            }

            @Override
            public double yawRateRadPerSec() {
                return drive.yawRateRadPerSec();
            }

            @Override
            public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
                return drive.maxAbsYawRateBetween(startSeconds, endSeconds);
            }
        };
    }

    /** Forgets the last confirmation when the pose was reset. Call every loop. */
    public void update() {
        Translation2d now = estimate.get().getTranslation();
        if (now.getDistance(lastEstimate) > maxStepMeters) {
            lastConfirmedTimestamp = Double.NaN;
        }
        lastEstimate = now;
    }

    /** Seconds since vision last confirmed the pose, or NaN when it has not since start-up or a reset. */
    public double ageSecs(double now) {
        update();
        return now - lastConfirmedTimestamp;
    }

    /** True when vision has confirmed the pose, and recently enough. */
    public boolean isConfirmed(double now) {
        return ageSecs(now) <= maxAgeSecs; // false for NaN (never confirmed)
    }
}
