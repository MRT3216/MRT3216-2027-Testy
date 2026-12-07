// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.auto;

import com.pathplanner.lib.commands.PathPlannerAuto;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * Starter autos for checking Testy's drive, odometry and path following.
 *
 * <p>The PathPlanner autos themselves are in {@code deploy/pathplanner/autos} (folder "Testing")
 * and show up in the chooser on their own. This class adds the autos that are easier to write in
 * code.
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
        return Commands.run(
                        () -> drive.runVelocity(new ChassisVelocities(TIMED_SPEED_METERS_PER_SEC, 0.0, 0.0)),
                        drive)
                .withTimeout(TIMED_SECONDS)
                .finallyDo(drive::stop)
                .withName("Test - Drive Forward (timed, no path)");
    }

    /**
     * Runs a PathPlanner auto that ends where it starts, and logs where the robot thinks it ended
     * relative to the start, under {@code Auto/ReturnCheck}.
     *
     * <p>That is the path-following error as odometry sees it. For odometry drift, also mark the
     * start on the floor with tape and measure how far the real robot ends from it: the two
     * numbers together separate "the controller did not get there" from "odometry is wrong".
     */
    public static Command returnToStartCheck(SwerveDrive drive, String autoName) {
        PathPlannerAuto auto = new PathPlannerAuto(autoName);
        // PathPlanner keeps the starting pose on the blue side; flip it the same way the auto does.
        Pose2d blueStart = auto.getStartingPose();
        return auto.finallyDo(
                        interrupted -> {
                            if (blueStart == null) {
                                // The auto file failed to load (PathPlanner already reported it).
                                return;
                            }
                            Pose2d start = AllianceFlipUtil.apply(blueStart);
                            Transform2d error = drive.getPose().minus(start);
                            Logger.recordOutput("Auto/ReturnCheck/StartPose", start);
                            Logger.recordOutput("Auto/ReturnCheck/EndPose", drive.getPose());
                            Logger.recordOutput(
                                    "Auto/ReturnCheck/ErrorMeters", error.getTranslation().getNorm());
                            Logger.recordOutput(
                                    "Auto/ReturnCheck/ErrorDegrees", error.getRotation().getDegrees());
                            Logger.recordOutput("Auto/ReturnCheck/Interrupted", interrupted);
                        })
                .withName(autoName + " (return check)");
    }
}
