// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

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

/**
 * Runs the whole robot headless in simulation: builds {@link RobotContainer} (so a constructor that
 * throws, a bad command requirement or a missing deploy file still fails the build, as the old
 * RobotContainerTest did), stays disabled for a short time, then runs the timed test auto, and fails
 * when
 *
 * <ul>
 *   <li>any loop throws,
 *   <li>loops overrun in a storm (more than a tenth of them slower than {@link #SLOW_LOOP_MS}),
 *   <li>a key from {@link RequiredLogKeys} never reached the log.
 * </ul>
 *
 * <p>It does not check values (pose accuracy, auto path following). One test only: PathPlanner's
 * AutoBuilder can be configured once per JVM, so everything runs in a single method.
 */
class RobotSimTest {
    private static final int DISABLED_LOOPS = 25;
    private static final int AUTO_LOOPS = 60; // about 1.2 s, with the 20 ms pause per loop
    private static final long LOOP_PAUSE_MS = 20;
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
        Thread.sleep(LOOP_PAUSE_MS);
    }

    @Test
    void robotRunsDisabledThenAutonomousAndLogsTheRequiredKeys() throws InterruptedException {
        assertTrue(HAL.initialize());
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
            Command auto = TestAutos.driveForwardTimed(container.getDrive());
            assertNotNull(auto);
            CommandScheduler.getInstance().schedule(auto);
            for (int i = 0; i < AUTO_LOOPS; i++) {
                loop(container);
            }
            assertTrue(auto.isScheduled(), "the timed auto should still be running after 1.2 s");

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
        }
    }
}
