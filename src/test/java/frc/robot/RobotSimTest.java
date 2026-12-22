// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.auto.TestAutos;
import frc.robot.constants.VisionConstants;
import java.util.ArrayList;
import java.util.Set;
import java.util.TreeSet;
import java.util.concurrent.ConcurrentHashMap;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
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
 *   <li>a key from {@link RequiredLogKeys} never reached the log.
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

            for (int i = 0; i < DISABLED_LOOPS; i++) {
                loop(container);
            }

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
