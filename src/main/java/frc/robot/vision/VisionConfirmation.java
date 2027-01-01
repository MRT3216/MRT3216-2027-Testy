// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import java.util.Optional;
import java.util.function.DoubleSupplier;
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
 * {@code maxDisagreementMeters} of it and the headings match within {@code maxHeadingErrorRad}.
 * Being fused is not enough: each measurement only moves the estimate part of the way, so just after
 * a restart the estimate can still be meters off, and vision never corrects the heading. A vision
 * pose that disagrees throws an earlier confirmation away. That includes a late frame from before a
 * reset, because fusing it has just moved the estimate away from what was confirmed. A view that Lib
 * refuses because its heading disagrees never gets here, so {@link #refusalsFrom} reports it.
 *
 * <p>Resetting the pose (an auto's starting pose, or the heading button) also throws the
 * confirmation away, and only a frame captured after the reset can confirm the new pose. The drive
 * does not announce a reset, but its pose history is empty from the reset until the next odometry
 * update, whatever the size of the change. So call {@link #checkForReset} right before every
 * odometry update: no reset can then go unseen, wherever in the loop it happened.
 */
public final class VisionConfirmation {
    private final VisionConsumer drive;
    private final Supplier<Pose2d> estimate;
    private final double maxAgeSecs;
    private final double maxDisagreementMeters;
    private final double maxHeadingErrorRad;
    /** Capture time of the newest vision pose that confirmed the estimate, NaN without one. */
    private double lastConfirmedTimestamp = Double.NaN;
    /** When the pose was last seen to be reset. */
    private double lastResetTimestamp = Double.NEGATIVE_INFINITY;
    /** Capture time of the newest view Lib refused for the heading. */
    private DoubleSupplier lastRefusal = () -> Double.NEGATIVE_INFINITY;

    /**
     * @param drive where the vision poses go
     * @param estimate the drive's estimated pose
     * @param maxAgeSecs the estimate stops counting as confirmed this long after the last
     *     confirming vision pose was captured
     * @param maxDisagreementMeters how far the estimate may be from a vision pose just fused
     * @param maxHeadingErrorRad how far the drive's heading, when the frame was captured, may be
     *     from the vision pose's
     */
    public VisionConfirmation(
            VisionConsumer drive,
            Supplier<Pose2d> estimate,
            double maxAgeSecs,
            double maxDisagreementMeters,
            double maxHeadingErrorRad) {
        this.drive = drive;
        this.estimate = estimate;
        this.maxAgeSecs = maxAgeSecs;
        this.maxDisagreementMeters = maxDisagreementMeters;
        this.maxHeadingErrorRad = maxHeadingErrorRad;
    }

    /**
     * Where to ask when a view was last refused for disagreeing with the heading ({@code
     * Vision::lastHeadingRefusalSecs}). A refusal as new as the confirming view, or newer, takes the
     * confirmation away until a later view confirms the pose again.
     */
    public void refusalsFrom(DoubleSupplier lastRefusalSecs) {
        lastRefusal = lastRefusalSecs;
    }

    /**
     * The drive, wrapped to watch the vision poses that reach it. Put this inside {@link
     * TagMap#gate}, so poses the gate drops do not count.
     */
    public VisionConsumer watchedDrive() {
        return new VisionConsumer() {
            @Override
            public void addVisionMeasurement(
                    Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
                drive.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
                if (!agrees(visionRobotPose, timestampSeconds)) {
                    lastConfirmedTimestamp = Double.NaN;
                } else if (timestampSeconds > lastResetTimestamp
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

    /**
     * True when the estimate matches a vision pose just fused. False for NaN. The heading is always
     * compared, although vision's heading std dev is infinite: that only means it is not fused.
     */
    private boolean agrees(Pose2d visionRobotPose, double timestampSeconds) {
        Pose2d robot = estimate.get();
        double distance = robot.getTranslation().getDistance(visionRobotPose.getTranslation());
        double headingError =
                drive.headingAt(timestampSeconds)
                        .orElse(robot.getRotation())
                        .minus(visionRobotPose.getRotation())
                        .getRadians();
        return distance <= maxDisagreementMeters && Math.abs(headingError) <= maxHeadingErrorRad;
    }

    /** Throws the confirmation away if the pose was reset since the last odometry update. */
    public void checkForReset(double now) {
        if (drive.headingAt(now).isEmpty()) {
            lastConfirmedTimestamp = Double.NaN;
            lastResetTimestamp = now;
        }
    }

    /** Seconds since vision last confirmed the pose, or NaN when nothing confirms it. */
    public double ageSecs(double now) {
        return lastRefusal.getAsDouble() >= lastConfirmedTimestamp
                ? Double.NaN
                : now - lastConfirmedTimestamp;
    }

    /** True when vision has confirmed the pose, and recently enough. */
    public boolean isConfirmed(double now) {
        return ageSecs(now) <= maxAgeSecs; // false for NaN (not confirmed)
    }
}
