// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.auto;

import static org.wpilib.units.Units.Seconds;

import bline.path.Path;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.auto.BLineFollower;
import org.mrt3216.lib.auto.BLinePaths;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command3.Command;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Starter autos for checking Testy's drive, odometry and path following.
 *
 * <p>Paths are BLine files in {@code deploy/autos/paths}; every auto is written here.
 */
public final class TestAutos {
    private TestAutos() {}

    /** Speed for {@link #driveForwardTimed}: slow enough to stop well inside a practice space. */
    public static final double TIMED_SPEED_METERS_PER_SEC = 1.0;

    /** Time for {@link #driveForwardTimed}: 1 m/s for 2 s is about 2 m. */
    public static final double TIMED_SECONDS = 2.0;

    /**
     * Drives straight forward (robot relative) at {@link #TIMED_SPEED_METERS_PER_SEC} for {@link
     * #TIMED_SECONDS}, then stops. It uses no path, no odometry and no vision, so it is the auto to
     * try first, and the fallback if path following misbehaves.
     */
    public static Command driveForwardTimed(SwerveDrive drive) {
        ChassisVelocities forward = new ChassisVelocities(TIMED_SPEED_METERS_PER_SEC, 0.0, 0.0);
        return drive.runRepeatedly(() -> drive.runVelocity(forward))
                .whenCanceled(drive::stop)
                .named("Drive Forward")
                .withTimeout(Seconds.of(TIMED_SECONDS));
    }

    /** Resets the pose to the path's start and follows it once, to measure where the robot stops. */
    public static Command followOnce(BLineFollower paths, String pathName) {
        return paths.build(BLinePaths.load(pathName)).withPoseReset();
    }

    /** Drives 2 m straight out and back, with the same check as {@link #sCurveAndBack}. */
    public static Command outAndBack(SwerveDrive drive, BLineFollower paths) {
        return returnCheck(drive, paths, "Forward 2m", "Back 2m", "Test - Out and Back (return check)");
    }

    /**
     * Drives the S curve out and back, and logs where the robot thinks it ended relative to the
     * start, under {@code Auto/ReturnCheck}.
     *
     * <p>That is the path-following error as odometry sees it. For odometry drift, also mark the
     * start on the floor with tape and measure how far the real robot ends from it: the two
     * numbers together separate "the controller did not get there" from "odometry is wrong".
     */
    public static Command sCurveAndBack(SwerveDrive drive, BLineFollower paths) {
        return returnCheck(
                drive, paths, "S Curve", "S Curve Return", "Test - S Curve and Back (return check)");
    }

    private static Command returnCheck(
            SwerveDrive drive, BLineFollower paths, String outName, String backName, String name) {
        Path out = BLinePaths.load(outName);
        Path back = BLinePaths.load(backName);
        return drive.run(
                        co -> {
                            co.await(paths.build(out).withPoseReset());
                            co.await(paths.build(back));
                            logReturnCheck(drive, out, false);
                        })
                .whenCanceled(() -> logReturnCheck(drive, out, true))
                .named(name);
    }

    private static void logReturnCheck(SwerveDrive drive, Path out, boolean interrupted) {
        // The file keeps the starting pose on the blue side; flip it the same way the path does.
        Pose2d start = AllianceFlipUtil.apply(out.getAuthoredStartPose().orElseThrow());
        Transform2d error = drive.getPose().minus(start);
        Logger.recordOutput("Auto/ReturnCheck/StartPose", start);
        Logger.recordOutput("Auto/ReturnCheck/EndPose", drive.getPose());
        Logger.recordOutput("Auto/ReturnCheck/ErrorMeters", error.getTranslation().getNorm());
        Logger.recordOutput("Auto/ReturnCheck/ErrorDegrees", error.getRotation().getDegrees());
        Logger.recordOutput("Auto/ReturnCheck/Interrupted", interrupted);
    }
}
