// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.auto.AutoBuilder;
import frc.robot.auto.TestAutos;
import frc.robot.constants.TeleopTuning;
import frc.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.ConcurrentHashMap;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.util.GeometryUtil;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;

/**
 * Runs the whole robot headless in simulation: builds {@link RobotContainer} (so a constructor that
 * throws, a bad command requirement or a missing deploy file still fails the build, as the old
 * RobotContainerTest did), stays disabled for a short time, then runs the timed test auto, and fails
 * when
 *
 * <ul>
 *   <li>the auto does not run for its whole timeout, or does not end after it,
 *   <li>any of the four simulated drive modules fails to move during the auto,
 *   <li>any loop throws,
 *   <li>loops overrun in a storm (more than a tenth of them slower than {@link #SLOW_LOOP_MS}),
 *   <li>a key from {@link RequiredLogKeys} never reached the log,
 *   <li>the X button has a tag to drive to before a camera has confirmed the robot's position, or
 *       has none after the simulated cameras did, or still has one after a pose reset or
 *       after the cameras stop.
 * </ul>
 *
 * <p>Robot time is simulated: timing is paused and each loop steps it by {@link #LOOP_SECONDS}, so
 * the auto's timeout does not depend on how fast the machine runs the loops. The short real sleep
 * only lets background threads (logger, NetworkTables) keep up.
 *
 * <p>It does not check values (pose accuracy, auto path following). One test only: PathPlanner's
 * AutoBuilder can be configured once per JVM, so everything runs in a single method.
 */
class RobotSimTest {
    private static final int MODULE_COUNT = 4;
    /** A tag with room for the robot in front of it. */
    private static final int X_BUTTON_TAG = 10;
    private static final int DISABLED_LOOPS = 25;
    private static final double LOOP_SECONDS = 0.02;
    /** Loops that fit inside the timed auto's timeout, with margin (1.2 s of a 2 s auto). */
    private static final int AUTO_LOOPS = (int) Math.round(0.6 * TestAutos.TIMED_SECONDS / LOOP_SECONDS);
    /** Loops that run past the timeout, with margin (to 2.4 s). */
    private static final int PAST_TIMEOUT_LOOPS =
            (int) Math.round(0.6 * TestAutos.TIMED_SECONDS / LOOP_SECONDS);
    private static final long LOOP_PAUSE_MS = 5;
    private static final long SLOW_LOOP_MS = 250;

    /** Remembers every key of every table the logger sends out. */
    private static final class KeyCollector implements LogDataReceiver {
        final Set<String> keys = ConcurrentHashMap.newKeySet();

        @Override
        public void putTable(LogTable table) {
            keys.addAll(table.getAll(false).keySet());
        }
    }

    private int slowLoops = 0;
    private int totalLoops = 0;

    private void loop(RobotContainer container) throws InterruptedException {
        long start = System.nanoTime();
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        CommandScheduler.getInstance().run();
        container.periodic();
        Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        long elapsedMs = (System.nanoTime() - start) / 1_000_000;
        totalLoops++;
        if (elapsedMs > SLOW_LOOP_MS) {
            slowLoops++;
        }
        SimHooks.stepTiming(LOOP_SECONDS);
        Thread.sleep(LOOP_PAUSE_MS);
    }

    @Test
    void robotRunsDisabledThenAutonomousAndLogsTheRequiredKeys() throws InterruptedException {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        Logger.AdvancedHooks.disableRobotBaseCheck();
        KeyCollector collector = new KeyCollector();
        Logger.addDataReceiver(collector);
        Logger.start();
        try {
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();

            RobotContainer container = new RobotContainer();
            container.getAutonomousCommand(); // reads the chooser; null when nothing is selected

            // The X button (drive to tag) needs a camera to have confirmed the position. Put the
            // robot 2 m in front of a tag: before any camera frame X has no target, and once the
            // simulated cameras have seen the tag it has one.
            Pose2d facingTag =
                    GeometryUtil.poseInFrontOfTag(
                            VisionConstants.FIELD.getTagPose(X_BUTTON_TAG).orElseThrow(), 2.0, 0.0);
            container.getDrive().setPose(facingTag);
            assertTrue(
                    TagApproach.poseInFrontOfNearestTag(
                                    VisionConstants.FIELD,
                                    container.getDrive().getPose(),
                                    TeleopTuning.MAX_TAG_DISTANCE_METERS,
                                    TeleopTuning.TAG_APPROACH_DISTANCE_METERS,
                                    TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS,
                                    TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS)
                            .isPresent(),
                    "test setup: there must be a tag X could drive to");
            assertTrue(
                    container.tagApproachTarget().isEmpty(),
                    "X must do nothing before any camera has confirmed the robot's position");

            for (int i = 0; i < DISABLED_LOOPS; i++) {
                loop(container);
            }
            assertTrue(
                    container.tagApproachTarget().isPresent(),
                    "X has a target once the cameras have confirmed the robot's position");
            // An auto sets its starting pose the way PathPlanner does: 1 m further from the same tag,
            // so a tag is still in range, but no camera has checked the new position.
            Pose2d resetPose =
                    GeometryUtil.poseInFrontOfTag(
                            VisionConstants.FIELD.getTagPose(X_BUTTON_TAG).orElseThrow(), 3.0, 0.0);
            AutoBuilder.resetOdom(resetPose).initialize();
            assertEquals(
                    0.0,
                    resetPose.getTranslation().getDistance(container.getDrive().getPose().getTranslation()),
                    1e-6,
                    "test setup: the pose was reset");
            assertTrue(
                    container.tagApproachTarget().isEmpty(),
                    "X must do nothing after a pose reset until a camera confirms the new position");
            for (int i = 0; i < DISABLED_LOOPS; i++) {
                loop(container);
            }
            assertTrue(
                    container.tagApproachTarget().isPresent(),
                    "X has a target once the cameras have confirmed the new position");

            // Time passes with no camera frames, as when the cameras drop out. AdvantageKit only
            // moves the clock at the start of a loop, so run one without the scheduler (no vision).
            SimHooks.stepTiming(TeleopTuning.MAX_VISION_AGE_SECS + 0.5);
            Logger.AdvancedHooks.invokePeriodicBeforeUser();
            assertTrue(
                    container.tagApproachTarget().isEmpty(),
                    "X must do nothing once the last camera confirmation is too old");
            Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);

            DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            double[] wheelPositionsBeforeAuto =
                    container.getDrive().getWheelRadiusCharacterizationPositions();
            Command auto = TestAutos.driveForwardTimed(container.getDrive());
            assertNotNull(auto);
            CommandScheduler.getInstance().schedule(auto);
            for (int i = 0; i < AUTO_LOOPS; i++) {
                loop(container);
            }
            assertTrue(
                    auto.isScheduled(),
                    "the timed auto should still be running after " + AUTO_LOOPS * LOOP_SECONDS + " s");
            double[] wheelPositionsDuringAuto =
                    container.getDrive().getWheelRadiusCharacterizationPositions();
            // Without these, a short or empty array would skip modules and still pass.
            assertEquals(MODULE_COUNT, wheelPositionsBeforeAuto.length, "module positions before auto");
            assertEquals(MODULE_COUNT, wheelPositionsDuringAuto.length, "module positions during auto");
            for (int module = 0; module < MODULE_COUNT; module++) {
                double travel =
                        Math.abs(wheelPositionsDuringAuto[module] - wheelPositionsBeforeAuto[module]);
                assertTrue(travel > 0.1, "sim module " + module + " must drive during timed auto");
            }

            for (int i = 0; i < PAST_TIMEOUT_LOOPS; i++) {
                loop(container);
            }
            assertFalse(
                    auto.isScheduled(),
                    "the timed auto should have ended at its " + TestAutos.TIMED_SECONDS + " s timeout");

            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().cancelAll();

            assertTrue(
                    slowLoops * 10 <= totalLoops,
                    () -> slowLoops + " of " + totalLoops + " loops took over " + SLOW_LOOP_MS + " ms");

            // The logger hands tables to its receivers on another thread: wait for the last ones.
            int cameras = VisionConstants.allCameras().size();
            long deadline = System.currentTimeMillis() + 4000;
            while (!collector.keys.containsAll(RequiredLogKeys.all(cameras))
                    && System.currentTimeMillis() < deadline) {
                Thread.sleep(20);
            }
            ArrayList<String> missing = new ArrayList<>(RequiredLogKeys.all(cameras));
            missing.removeAll(collector.keys);
            assertTrue(
                    missing.isEmpty(),
                    () ->
                            "required log keys never written: "
                                    + missing
                                    + "\nkeys that were written:\n"
                                    + String.join("\n", new TreeSet<>(collector.keys)));
        } finally {
            CommandScheduler.getInstance().cancelAll();
            Logger.end();
            SimHooks.resumeTiming();
        }
    }
}
