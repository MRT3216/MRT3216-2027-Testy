// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import java.util.Optional;
import java.util.function.Supplier;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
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
 */
public final class VisionConfirmation {
    private final double maxAgeSecs;
    private final double maxDisagreementMeters;
    /** Capture time of the newest vision pose that confirmed the estimate, NaN before the first. */
    private double lastConfirmedTimestamp = Double.NaN;

    /**
     * @param maxAgeSecs the estimate stops counting as confirmed this long after the last
     *     confirming vision pose was captured
     * @param maxDisagreementMeters how far the estimate may be from a vision pose just fused
     */
    public VisionConfirmation(double maxAgeSecs, double maxDisagreementMeters) {
        this.maxAgeSecs = maxAgeSecs;
        this.maxDisagreementMeters = maxDisagreementMeters;
    }

    /**
     * Wraps the drive to watch the vision poses that reach it. Put this inside {@link TagMap#gate},
     * so poses the gate drops do not count.
     *
     * @param drive where the vision poses go
     * @param estimate the drive's estimated pose
     */
    public VisionConsumer watch(VisionConsumer drive, Supplier<Pose2d> estimate) {
        return new VisionConsumer() {
            @Override
            public void addVisionMeasurement(
                    Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
                drive.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
                double disagreement =
                        estimate.get().getTranslation().getDistance(visionRobotPose.getTranslation());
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

    /** Seconds since vision last confirmed the pose, or NaN when it never has. */
    public double ageSecs(double now) {
        return now - lastConfirmedTimestamp;
    }

    /** True when vision has confirmed the pose, and recently enough. */
    public boolean isConfirmed(double now) {
        return ageSecs(now) <= maxAgeSecs; // false for NaN (never confirmed)
    }
}
