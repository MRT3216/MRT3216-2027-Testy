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
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;
import java.util.TreeMap;
import java.util.concurrent.ConcurrentHashMap;
import org.junit.jupiter.api.Test;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.util.GeometryUtil;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.util.SystemLoadMonitor;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.Topic;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.simulation.XboxControllerSim;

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
 *   <li>a tile of the Elastic layout shows a topic the robot does not publish, or of another type,
 *   <li>holding X drives to a tag before a camera has confirmed the robot's position, after a pose
 *       reset or after the cameras stop, or does not drive once they have confirmed it,
 *   <li>a driver button does not do what {@link DriverControlsSim} expects,
 *   <li>View with a camera or tag number that does not exist throws, or logs no error.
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
    /** How far in front of the tag the X-button check starts. */
    private static final double X_START_METERS = 2.0;
    private static final int DISABLED_LOOPS = 25;
    /** Enough loops for the simulated cameras to confirm the pose. */
    private static final int CONFIRM_LOOPS = 15;
    /** The dashboard value for the oldest vision frame to accept. */
    private static final NetworkTableEntry VISION_MAX_AGE =
            NetworkTableInstance.getDefault().getEntry("/Tuning/Vision/MaxAgeSecs");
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
        volatile String transformCheckError = "";

        @Override
        public void putTable(LogTable table) {
            keys.addAll(table.getAll(false).keySet());
            transformCheckError = table.get("RealOutputs/Vision/TransformCheck/Error", "");
        }
    }

    private final SystemLoadMonitor systemLoad = new SystemLoadMonitor();
    private int slowLoops = 0;
    private int totalLoops = 0;

    private void loop(RobotContainer container) throws InterruptedException {
        long start = System.nanoTime();
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        CommandScheduler.getInstance().run();
        container.periodic();
        // Lib's MrtRobot runs these two each loop; this test runs the robot without it.
        MatchSummary.shared().periodic(Logger.getTimestamp() / 1e6);
        systemLoad.update();
        Logger.AdvancedHooks.invokePeriodicAfterUser(0, 0);
        long elapsedMs = (System.nanoTime() - start) / 1_000_000;
        totalLoops++;
        if (elapsedMs > SLOW_LOOP_MS) {
            slowLoops++;
        }
        SimHooks.stepTiming(LOOP_SECONDS);
        Thread.sleep(LOOP_PAUSE_MS);
    }

    /** Turns every camera off (its frames are rejected as too old) or back on, by the dashboard. */
    private void setCamerasOn(boolean on, RobotContainer container) throws InterruptedException {
        VISION_MAX_AGE.setDouble(on ? VisionConstants.PARAMS.maxAgeSecs() : -1.0);
        loops(container, 2);
    }

    private void loops(RobotContainer container, int count) throws InterruptedException {
        for (int i = 0; i < count; i++) {
            loop(container);
        }
    }

    /** Holds the driver's X button for a few loops and says if the drive to a tag took the drive. */
    private boolean holdingXDrivesToATag(RobotContainer container) throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        driver.setXButton(true);
        driver.notifyNewData();
        loops(container, 3);
        boolean driving = container.getDrive().getCurrentCommand() instanceof DriveToPose;
        driver.setXButton(false);
        driver.notifyNewData();
        loops(container, 2);
        assertFalse(
                container.getDrive().getCurrentCommand() instanceof DriveToPose,
                "releasing X stops the drive to the tag");
        return driving;
    }

    /** A spot on the field, facing a tag, from which X drives straight at that tag. Any season. */
    private static Pose2d spotFacingATag() {
        for (FieldTag tag : VisionConstants.FIELD.getTags()) {
            Pose2d spot = GeometryUtil.poseInFrontOfTag(tag.getPose(), X_START_METERS, 0.0);
            Pose2d target =
                    GeometryUtil.poseInFrontOfTag(
                            tag.getPose(), TeleopTuning.TAG_APPROACH_DISTANCE_METERS, 0.0);
            boolean drivesToThisTag =
                    TagApproach.poseInFrontOfNearestTag(
                                    VisionConstants.FIELD,
                                    spot,
                                    TeleopTuning.MAX_TAG_DISTANCE_METERS,
                                    TeleopTuning.TAG_APPROACH_DISTANCE_METERS,
                                    TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS,
                                    TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS)
                            .filter(target::equals)
                            .isPresent();
            if (drivesToThisTag
                    && TagApproach.footprintInsideField(
                            VisionConstants.FIELD,
                            spot,
                            TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS,
                            TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS)) {
                return spot;
            }
        }
        throw new AssertionError("no tag has room for the robot in front of it");
    }

    /**
     * Holds X with the robot 2 m in front of a tag: it must drive only while the cameras have
     * confirmed the robot's position.
     */
    private void checkXButtonNeedsVision(RobotContainer container) throws InterruptedException {
        Pose2d facingTag = spotFacingATag();
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        setCamerasOn(false, container);
        CommandScheduler.getInstance().schedule(AutoBuilder.resetOdom(facingTag));
        loops(container, 2);
        assertFalse(holdingXDrivesToATag(container), "X before any camera confirmed the position");

        setCamerasOn(true, container);
        loops(container, CONFIRM_LOOPS);
        assertTrue(holdingXDrivesToATag(container), "X with the position confirmed");

        // A small move and a turn on the spot, with PathPlanner's own reset: no camera has checked
        // either new pose. Each is done both ways an auto can: as its first step, which runs when the
        // auto is scheduled (before the loop, so before that loop's odometry), and as a later step,
        // which runs inside the scheduler.
        for (Transform2d change :
                List.of(
                        new Transform2d(0.1, 0.0, Rotation2d.ZERO),
                        new Transform2d(0.0, 0.0, Rotation2d.fromDegrees(5.0)))) {
            for (boolean firstStep : new boolean[] {true, false}) {
                setCamerasOn(false, container);
                Pose2d before = container.getDrive().getPose();
                Command reset = AutoBuilder.resetOdom(before.transformBy(change));
                CommandScheduler.getInstance()
                        .schedule(firstStep ? reset : Commands.waitSeconds(0.0).andThen(reset));
                loop(container); // the later step resets in here, after the buttons are read
                String how = "a pose reset by " + change + (firstStep ? ", first step" : ", later step");
                assertFalse(holdingXDrivesToATag(container), "X after " + how);
                assertFalse(before.equals(container.getDrive().getPose()), "test setup: " + how);

                setCamerasOn(true, container);
                loops(container, CONFIRM_LOOPS);
                assertTrue(holdingXDrivesToATag(container), "X once confirmed after " + how);
            }
        }

        setCamerasOn(false, container);
        loops(container, (int) Math.ceil(TeleopTuning.MAX_VISION_AGE_SECS / LOOP_SECONDS));
        assertFalse(holdingXDrivesToATag(container), "X with the last confirmation too old");
        setCamerasOn(true, container);

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        loops(container, 2);
    }

    /**
     * The heading goes wrong without a pose reset (a gyro jump). Lib refuses what the cameras then
     * see, so nothing reaches the drive, and X must not run on the confirmation from just before.
     */
    private void checkXButtonRefusesAfterAHeadingJump(RobotContainer container)
            throws InterruptedException {
        // A spot on the 2026 field where the cameras still see two tags after the turn: only a
        // multi-tag view that Lib refuses for the heading is reported.
        Pose2d spot = new Pose2d(8.81, 4.03, Rotation2d.ZERO);
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        container.getDrive().setSimTruePose(spot);
        CommandScheduler.getInstance().schedule(AutoBuilder.resetOdom(spot));
        setCamerasOn(true, container);
        loops(container, CONFIRM_LOOPS);
        assertTrue(holdingXDrivesToATag(container), "X with the position confirmed");

        // Turning the simulated robot under an unchanged estimate looks the same to the cameras.
        container
                .getDrive()
                .setSimTruePose(new Pose2d(spot.getTranslation(), Rotation2d.PI));
        // Long enough for frames taken since the turn to arrive, and well inside the confirmation age.
        loops(container, CONFIRM_LOOPS);
        assertFalse(holdingXDrivesToATag(container), "X after the heading jumped");

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        loops(container, 2);
    }

    /** What the driver's buttons do (see {@link DriverControlsSim}). */
    private void checkDriverControls(RobotContainer container) throws InterruptedException {
        DriverControlsSim controls =
                new DriverControlsSim(container.getDrive(), count -> loops(container, count));
        Pose2d facingTag = spotFacingATag();
        DriverControlsSim.PlaceRobot placeInFrontOfTag =
                () -> {
                    CommandScheduler.getInstance().schedule(AutoBuilder.resetOdom(facingTag));
                    loops(container, CONFIRM_LOOPS);
                };
        controls.checkButtonsHeldBeforeEnable(placeInFrontOfTag);
        controls.checkButtonsDuringAuto(placeInFrontOfTag);
        setCamerasOn(false, container);
        controls.checkMenuNeedsAHold();
        controls.checkMenuHeldSinceAuto();
        controls.checkMenuHeldIntoAuto();
        controls.checkSticksDoNothingInAuto();
        setCamerasOn(true, container);
        controls.checkMenuEndsTheHeldButton(placeInFrontOfTag);
        controls.checkFirmPushCancelsTheDriveToATag(placeInFrontOfTag);
    }

    /**
     * Presses View with each number typed under /Tuning/TransformCheck. A camera or tag that does
     * not exist must log an error and start nothing; a good pair must start the check.
     */
    private void checkViewRejectsBadNumbers(RobotContainer container, KeyCollector collector)
            throws InterruptedException {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();

        int cameras = VisionConstants.allCameras().size();
        int tag = VisionConstants.FIELD.getTags().get(0).getID();
        pressView(container, collector, cameras, tag, "No camera " + cameras);
        pressView(container, collector, -1, tag, "No camera -1");
        pressView(container, collector, 0, -1, "No tag -1");
        // The good pair starts the check: it writes its sample count after 2 s.
        String samples =
                "/RealOutputs/Vision/TransformCheck/"
                        + VisionConstants.allCameras().get(0).name()
                        + "/Samples";
        pressView(container, collector, 0, tag, "");
        loops(container, (int) Math.ceil(2.2 / LOOP_SECONDS));
        long deadline = System.currentTimeMillis() + 4000;
        while (!collector.keys.contains(samples) && System.currentTimeMillis() < deadline) {
            Thread.sleep(20);
        }
        assertTrue(collector.keys.contains(samples), "View with a good camera and tag runs the check");

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        CommandScheduler.getInstance().cancelAll();
        loops(container, 2);
    }

    private void pressView(
            RobotContainer container, KeyCollector collector, int camera, int tag, String error)
            throws InterruptedException {
        NetworkTableInstance.getDefault().getEntry("/Tuning/TransformCheck/Camera").setDouble(camera);
        NetworkTableInstance.getDefault().getEntry("/Tuning/TransformCheck/TagId").setDouble(tag);
        loops(container, 2);
        XboxControllerSim driver = new XboxControllerSim(0);
        driver.setViewButton(true);
        driver.notifyNewData();
        loops(container, 3);
        // The logger hands tables to its receivers on another thread.
        long deadline = System.currentTimeMillis() + 4000;
        while (!matches(collector.transformCheckError, error) && System.currentTimeMillis() < deadline) {
            Thread.sleep(20);
        }
        String logged = collector.transformCheckError;
        assertTrue(matches(logged, error), () -> "View logged \"" + logged + "\", not \"" + error + '"');
        driver.setViewButton(false);
        driver.notifyNewData();
        loops(container, 2);
    }

    private static boolean matches(String logged, String expected) {
        return expected.isEmpty() ? logged.isEmpty() : logged.startsWith(expected);
    }

    /** Every tile of the Elastic layout shows a topic the robot publishes, of the type it expects. */
    private static void checkDashboardTopics() throws InterruptedException, IOException {
        Map<String, String> problems = dashboardProblems();
        long deadline = System.currentTimeMillis() + 4000;
        while (!problems.isEmpty() && System.currentTimeMillis() < deadline) {
            Thread.sleep(20); // the logger publishes on another thread
            problems = dashboardProblems();
        }
        assertEquals(Map.of(), problems, "dashboard tiles the robot does not feed");
    }

    private static Map<String, String> dashboardProblems() throws IOException {
        Map<String, String> published = new TreeMap<>();
        for (Topic topic : NetworkTableInstance.getDefault().getTopics()) {
            if (topic.exists()) {
                published.put(topic.getName(), topic.getTypeString());
            }
        }
        Map<String, String> problems = new TreeMap<>();
        for (DashboardLayout.Tile tile : DashboardLayout.tiles()) {
            String where = tile.tab() + " / " + tile.title() + ": " + tile.topic();
            String type = published.get(tile.topic());
            // Tiles that read a whole table: the one topic in it that they cannot work without.
            String needed =
                    switch (tile.type()) {
                        case "Dropdown Chooser" -> "/options";
                        case "Field" -> "/Robot";
                        case "Alerts" -> "/errors";
                        default -> "/";
                    };
            boolean isTable = published.containsKey(tile.topic() + needed);
            if (DashboardLayout.NOT_IN_THE_SIM_TEST.contains(tile.topic())) {
                if (type != null) {
                    problems.put(where, "is published: take it off the list");
                }
            } else if (tile.dataType() == null ? !isTable : type == null) {
                problems.put(where, "is not published");
            } else if (tile.dataType() != null && !tile.dataType().equals(type)) {
                problems.put(where, "is " + type + ", the tile expects " + tile.dataType());
            }
        }
        return problems;
    }

    @Test
    void robotRunsDisabledThenAutonomousAndLogsTheRequiredKeys()
            throws InterruptedException, IOException {
        assertTrue(HAL.initialize());
        SimHooks.pauseTiming();
        Logger.AdvancedHooks.disableRobotBaseCheck();
        KeyCollector collector = new KeyCollector();
        Logger.addDataReceiver(collector);
        Logger.addDataReceiver(new NT4Publisher()); // what the dashboard reads
        Logger.start();
        try {
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();

            LoggedTunableNumber.setTuningMode(true); // so the test can turn the cameras off
            RobotContainer container = new RobotContainer();
            container.getAutonomousCommand(); // reads the chooser; null when nothing is selected

            for (int i = 0; i < DISABLED_LOOPS; i++) {
                loop(container);
            }
            checkXButtonNeedsVision(container);
            checkDriverControls(container);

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

            checkDashboardTopics();
            // Last: a check that runs publishes topics the dashboard check expects to be absent.
            checkViewRejectsBadNumbers(container, collector);
            // Last of all: after it the simulated robot no longer follows pose resets.
            checkXButtonRefusesAfterAHeadingJump(container);
        } finally {
            LoggedTunableNumber.setTuningMode(false);
            CommandScheduler.getInstance().cancelAll();
            Logger.end();
            SimHooks.resumeTiming();
        }
    }
}
