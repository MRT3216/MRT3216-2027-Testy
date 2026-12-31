// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
import org.mrt3216.lib.auto.BLineFollower;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.GeometryUtil;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.util.MatchSummary;
import org.mrt3216.lib.util.SystemLoadMonitor;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.networktables.NetworkTableEntry;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;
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
 *   <li>on either alliance, the sticks, the heading reset, A or B do the wrong thing, the BLine auto
 *       does not end where it should, or a disable does not stop the robot,
 *   <li>a SysId routine does not drive, or does not stop.
 * </ul>
 *
 * <p>Robot time is simulated: timing is paused and each loop steps it by {@link #LOOP_SECONDS}, so
 * the auto's timeout does not depend on how fast the machine runs the loops. The short real sleep
 * only lets background threads (logger, NetworkTables) keep up.
 *
 * <p>One test only: v3 has no way to unregister a mechanism, so a second container would share the scheduler.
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
    /** The acceleration limit in {@code autos/config.json}. */
    private static final double PATH_MAX_ACCELERATION = 2.0;
    /** Measured over 0.1 s, so one uneven loop does not count. */
    private static final int ACCELERATION_LOOPS = 5;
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

    private final SystemLoadMonitor systemLoad = new SystemLoadMonitor();
    private int slowLoops = 0;
    private int totalLoops = 0;

    private void loop(RobotContainer container) throws InterruptedException {
        long start = System.nanoTime();
        Logger.AdvancedHooks.invokePeriodicBeforeUser();
        Scheduler.getDefault().run();
        container.periodic();
        // Lib's MrtRobot runs these two each loop; this test runs the robot without it.
        MatchSummary.shared().periodic(Logger.getTimestampNanos() / 1e9);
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

    private static boolean drivingToPose(RobotContainer container) {
        return container.getDrive().getRunningCommands().stream().anyMatch(DriveToPose.class::isInstance);
    }

    /** What an auto's first step does: put the odometry at a pose. */
    private static Command resetOdom(RobotContainer container, Pose2d pose) {
        return container.getDrive().run(co -> container.getDrive().setPose(pose)).named("Reset Odometry");
    }

    /** Holds the driver's X button for a few loops and says if the drive to a tag took the drive. */
    private boolean holdingXDrivesToATag(RobotContainer container) throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        driver.setXButton(true);
        driver.notifyNewData();
        loops(container, 3);
        boolean driving = drivingToPose(container);
        driver.setXButton(false);
        driver.notifyNewData();
        loops(container, 2);
        assertFalse(drivingToPose(container), "releasing X stops the drive to the tag");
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
        Scheduler.getDefault().schedule(resetOdom(container, facingTag));
        loops(container, 2);
        assertFalse(holdingXDrivesToATag(container), "X before any camera confirmed the position");

        setCamerasOn(true, container);
        loops(container, CONFIRM_LOOPS);
        assertTrue(holdingXDrivesToATag(container), "X with the position confirmed");

        // A small move and a turn on the spot, with an auto's reset: no camera has checked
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
                Command reset = resetOdom(container, before.transformBy(change));
                Scheduler.getDefault()
                        .schedule(
                                firstStep
                                        ? reset
                                        : Command.noRequirements(co -> co.await(reset)).named("Later Step"));
                loop(container); // the later step resets in here, after the buttons are read
                String how = "a pose reset by " + change + (firstStep ? ", first step" : ", later step");
                assertFalse(holdingXDrivesToATag(container), "X after " + how);
                assertFalse(before.equals(container.getDrive().getPose()), "test setup: " + how);

                setCamerasOn(true, container);
                loops(container, CONFIRM_LOOPS);
                assertTrue(holdingXDrivesToATag(container), "X once confirmed after " + how);
            }
        }

        checkMenuEndsADriveToATag(container);
        Scheduler.getDefault().schedule(resetOdom(container, facingTag));
        loops(container, CONFIRM_LOOPS);
        assertTrue(holdingXDrivesToATag(container), "X works again once the heading is right");

        setCamerasOn(false, container);
        loops(container, (int) Math.ceil(TeleopTuning.MAX_VISION_AGE_SECS / LOOP_SECONDS));
        assertFalse(holdingXDrivesToATag(container), "X with the last confirmation too old");
        setCamerasOn(true, container);

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        loops(container, 2);
    }

    /** B keeps the wheels locked while A, X or Menu is pressed, where X would drive to a tag. */
    private void checkBLock(RobotContainer container) throws InterruptedException {
        setMode(RobotMode.TELEOPERATED, true);
        Scheduler.getDefault().schedule(resetOdom(container, spotFacingATag()));
        loops(container, CONFIRM_LOOPS);
        assertTrue(holdingXDrivesToATag(container), "test setup: X would drive to a tag here");
        new BLockSim(container.getDrive(), count -> loops(container, count)).check();
    }

    /** Picks an auto the way a 2027 dashboard does: it writes the name next to the current choice. */
    private void checkDashboardPicksTheAuto(RobotContainer container) throws InterruptedException {
        try (StringPublisher pick =
                NetworkTableInstance.getDefault()
                        .getStringTopic("/Auto Choices/selected/tune")
                        .publish()) {
            pick.set("Test - S Curve");
            loops(container, 2);
            assertNotNull(container.getAutonomousCommand(), "the dashboard's choice reaches the robot");
            assertEquals("FollowPath", container.getAutonomousCommand().name());
            pick.set("Test - Out and Back (return check)");
            loops(container, 2);
            assertEquals(
                    "Test - Out and Back (return check)", container.getAutonomousCommand().name());
        }
    }

    /**
     * Before any heading reset, auto or camera: a blue robot that was placed facing away from its
     * drivers drives away from them. {@link StartHeadingSimTest} has the rest, red included.
     */
    private void checkStickRightAfterStart(RobotContainer container) throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        setMode(RobotMode.TELEOPERATED, true);
        driver.setLeftY(-0.8); // forward
        driver.notifyNewData();
        loops(container, 25);
        double forward = container.getDrive().getChassisVelocities().vx;
        assertTrue(forward > 0.5, "stick forward drives the robot forward, got " + forward + " m/s");
        driver.setLeftY(0.0);
        driver.notifyNewData();
        setMode(RobotMode.TELEOPERATED, false);
        loops(container, 25);
    }

    /** The robot has to stand still for it, so View must work without enabling. */
    private void checkCameraMountCheckWhileDisabled(RobotContainer container)
            throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        driver.setViewButton(true);
        driver.notifyNewData();
        loops(container, 3);
        assertTrue(
                Scheduler.getDefault().getRunningCommands().stream()
                        .anyMatch(command -> command.name().equals("Camera Mount Check")),
                "View starts the camera mount check on a disabled robot");
        driver.setViewButton(false);
        driver.notifyNewData();
        loops(container, 2);
    }

    private static void setMode(RobotMode mode, boolean enabled) {
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
    }

    private static String runningOnDrive(RobotContainer container) {
        return container.getDrive().getRunningCommands().stream().map(Command::name).toList().toString();
    }

    /** Changes a pose between WPILib's frame and one measured from the blue corner, either way. */
    private static Pose2d halfTurn(Pose2d pose) {
        return new Pose2d(
                VisionConstants.FIELD.getFieldLength() / 2.0 - pose.getX(),
                VisionConstants.FIELD.getFieldWidth() / 2.0 - pose.getY(),
                pose.getRotation().plus(Rotation2d.PI));
    }

    /**
     * Where the robot is, measured from our own driver station's right-hand corner with X away from
     * the drivers, so the numbers below are the same for both alliances.
     */
    private static Pose2d robot(RobotContainer container) {
        return halfTurn(AllianceFlipUtil.apply(container.getDrive().getPose()));
    }

    /** Puts the odometry at a pose measured the same way. */
    private static Command resetAtOurCorner(RobotContainer container, double x, double y, double degrees) {
        Pose2d fromCorner = new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
        return resetOdom(container, AllianceFlipUtil.apply(halfTurn(fromCorner)));
    }

    private static void setAlliance(AllianceStationID station) {
        DriverStationSim.setAllianceStationId(station);
        DriverStationSim.notifyNewData();
    }

    /** Left stick, Menu, A and B in teleop, then a disable with the stick still pushed. */
    private void checkTeleopDriving(RobotContainer container) throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        setMode(RobotMode.TELEOPERATED, true);
        Scheduler.getDefault().schedule(resetAtOurCorner(container, 4.0, 4.0, 0.0));
        loops(container, 2);
        assertEquals("[Joystick Drive]", runningOnDrive(container));

        driver.setLeftY(-0.8); // forward
        driver.notifyNewData();
        loops(container, 50);
        Pose2d afterStick = robot(container);
        assertTrue(afterStick.getX() > 4.5, "stick forward drives away from the drivers, got " + afterStick);
        assertEquals(4.0, afterStick.getY(), 0.05);

        // Turn away from 0, then hold A: it holds the nearest 45, and the stick still drives.
        Scheduler.getDefault().schedule(resetAtOurCorner(container, 4.0, 4.0, 35.0));
        loops(container, 2);
        driver.setAButton(true);
        driver.notifyNewData();
        loops(container, 60);
        assertEquals("[Hold Nearest 45, Joystick Drive At Angle]", runningOnDrive(container));
        assertEquals(45.0, robot(container).getRotation().getDegrees(), 2.0);
        assertTrue(robot(container).getX() > 4.5, "the stick still drives with A held");
        driver.setAButton(false);
        driver.setBButton(true);
        driver.notifyNewData();
        loops(container, 30);
        assertEquals("[X Lock]", runningOnDrive(container));
        assertEquals(0.0, container.getDrive().getChassisVelocities().vx, 0.05);
        driver.setBButton(false);
        driver.notifyNewData();
        loops(container, 25);
        assertEquals("[Joystick Drive]", runningOnDrive(container));

        // The scheduler cancels the drive's commands on disable, and does not start the default one.
        assertTrue(container.getDrive().getChassisVelocities().vx > 1.0, "driving when disabled");
        setMode(RobotMode.TELEOPERATED, false);
        loops(container, 50);
        Pose2d stopped = container.getDrive().getPose();
        loops(container, 25);
        assertEquals(
                0.0,
                container.getDrive().getPose().getTranslation().getDistance(stopped.getTranslation()),
                0.01,
                "a disabled robot does not drive with the stick held");
        assertEquals("[]", runningOnDrive(container));

        // Menu, still disabled: wherever the robot points becomes "away from the drivers".
        assertEquals(45.0, robot(container).getRotation().getDegrees(), 15.0, "test setup: turned");
        driver.setMenuButton(true);
        driver.notifyNewData();
        loops(container, 3);
        assertEquals(0.0, robot(container).getRotation().getDegrees(), 0.5);
        driver.setMenuButton(false);
        driver.setLeftY(0.0);
        driver.notifyNewData();
        loops(container, 2);
    }

    /**
     * Runs each BLine auto to its end. The robot may not pass the end of a path, brake harder than the
     * limit in {@code autos/config.json}, or keep moving once the auto is over.
     */
    private void checkBLineAutos(RobotContainer container) throws InterruptedException {
        SwerveDrive drive = container.getDrive();
        BLineFollower paths = container.getPaths();
        checkBLineAuto(container, TestAutos.followOnce(paths, "Forward 2m"), 3.0, 2.0, 0.0);
        checkBLineAuto(container, TestAutos.outAndBack(drive, paths), 1.0, 2.0, 0.0);
        checkBLineAuto(container, TestAutos.followOnce(paths, "S Curve"), 3.0, 3.5, 90.0);
        checkBLineAuto(container, TestAutos.sCurveAndBack(drive, paths), 1.0, 2.0, 0.0);
    }

    private void checkBLineAuto(
            RobotContainer container, Command auto, double endX, double endY, double endDegrees)
            throws InterruptedException {
        String name = auto.name() + " to x " + endX + ", y " + endY;
        setMode(RobotMode.AUTONOMOUS, true);
        Scheduler.getDefault().schedule(auto);
        loop(container); // resets the pose
        double farthestX = 0.0;
        double nearestX = Double.POSITIVE_INFINITY;
        double seconds = 0.0;
        double hardest = 0.0;
        double fastest = 0.0;
        List<Translation2d> velocities = new ArrayList<>();
        while (Scheduler.getDefault().isScheduledOrRunning(auto) && seconds < 20.0) {
            loop(container);
            seconds += LOOP_SECONDS;
            Pose2d pose = robot(container);
            farthestX = Math.max(farthestX, pose.getX());
            nearestX = Math.min(nearestX, pose.getX());
            ChassisVelocities field = container.getDrive().getFieldVelocities();
            velocities.add(new Translation2d(field.vx, field.vy));
            fastest = Math.max(fastest, velocities.getLast().getNorm());
            int before = velocities.size() - 1 - ACCELERATION_LOOPS;
            if (before >= 0) {
                hardest =
                        Math.max(
                                hardest,
                                velocities.getLast().getDistance(velocities.get(before))
                                        / (ACCELERATION_LOOPS * LOOP_SECONDS));
            }
        }
        double endSpeed = velocities.getLast().getNorm();
        assertFalse(Scheduler.getDefault().isScheduledOrRunning(auto), name + " ends by itself");
        Pose2d end = robot(container);
        loops(container, 50);
        Pose2d later = robot(container);
        System.out.printf(
                "%s: %.1f s, x %.3f to %.3f, %.2f m/s, %.2f m/s^2, %.2f m/s at the end, then moved %.3f m%n",
                name, seconds, nearestX, farthestX, fastest, hardest, endSpeed,
                later.getTranslation().getDistance(end.getTranslation()));
        assertEquals(3.0, farthestX, 0.05, name + " reaches the far end and does not pass it");
        assertTrue(nearestX > 0.95, name + " does not pass its start on the way back, got " + nearestX);
        assertTrue(hardest < PATH_MAX_ACCELERATION * 1.25, name + " is gentle, got " + hardest + " m/s^2");
        assertTrue(endSpeed < 0.2, name + " is slow at its end, got " + endSpeed + " m/s");
        assertEquals(0.0, later.getTranslation().getDistance(new Translation2d(endX, endY)), 0.05, name);
        assertEquals(endDegrees, later.getRotation().getDegrees(), 4.0, name);
        assertEquals(
                0.0, later.getTranslation().getDistance(end.getTranslation()), 0.03, name + " stays stopped");
        setMode(RobotMode.AUTONOMOUS, false);
        loops(container, 2);
    }

    /** Menu changes the heading, and with it where the tag seems to be: the drive to it must end. */
    private void checkMenuEndsADriveToATag(RobotContainer container) throws InterruptedException {
        XboxControllerSim driver = new XboxControllerSim(0);
        driver.setXButton(true);
        driver.notifyNewData();
        loops(container, 3);
        assertTrue(drivingToPose(container), "test setup: X drives to the tag");
        driver.setMenuButton(true);
        driver.notifyNewData();
        for (int i = 0; i < 25; i++) {
            loop(container);
            assertFalse(i > 0 && drivingToPose(container), "Menu ends the drive to the tag, loop " + i);
        }
        assertEquals(0.0, robot(container).getRotation().getDegrees(), 1.0, "Menu reset the heading");
        assertEquals("[Joystick Drive]", runningOnDrive(container), "the sticks have the drive again");
        driver.setMenuButton(false);
        driver.setXButton(false);
        driver.notifyNewData();
        loops(container, 2);
    }

    /** A disable in the middle of an auto stops the robot, and enabling again does not resume it. */
    private void checkDisableDuringAuto(RobotContainer container) throws InterruptedException {
        setMode(RobotMode.AUTONOMOUS, true);
        Command auto = TestAutos.sCurveAndBack(container.getDrive(), container.getPaths());
        Scheduler.getDefault().schedule(auto);
        loops(container, 50);
        assertTrue(robot(container).getX() > 1.2, "the auto is driving, got " + robot(container));
        setMode(RobotMode.AUTONOMOUS, false);
        loops(container, 25);
        assertFalse(Scheduler.getDefault().isScheduledOrRunning(auto), "a disable cancels the auto");
        Pose2d stopped = robot(container);
        setMode(RobotMode.AUTONOMOUS, true);
        loops(container, 25);
        assertEquals(
                0.0, robot(container).getTranslation().getDistance(stopped.getTranslation()), 0.02);
        setMode(RobotMode.AUTONOMOUS, false);
        loops(container, 2);
    }

    /** One SysId routine: ramps the drive motors up, then stops when cancelled. */
    private void checkSysId(RobotContainer container) throws InterruptedException {
        setMode(RobotMode.UTILITY, true);
        Command sysId = container.getDrive().sysIdQuasistatic(SysIdRoutine.Direction.FORWARD);
        Scheduler.getDefault().schedule(sysId);
        loops(container, 150);
        assertTrue(Scheduler.getDefault().isScheduledOrRunning(sysId));
        double speed = container.getDrive().getChassisVelocities().vx;
        assertTrue(speed > 0.3, "the ramp drives forward, got " + speed + " m/s");
        Scheduler.getDefault().cancel(sysId);
        loops(container, 50);
        assertEquals(0.0, container.getDrive().getChassisVelocities().vx, 0.05, "stops when cancelled");
        setMode(RobotMode.UTILITY, false);
        loops(container, 2);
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
        Logger.setTunablePrefix(""); // as Lib's MrtRobot does: puts /Tuning/... where VISION_MAX_AGE looks
        Logger.addDataReceiver(collector);
        Logger.addDataReceiver(new NT4Publisher()); // what the dashboard reads
        Logger.start();
        try {
            DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();

            LoggedTunableNumber.setTuningMode(true); // so the test can turn the cameras off
            // Built before the program has started, as on the robot: Commands v3 ties what is made in a
            // robot mode to that mode, and drops it when the mode ends.
            RobotState.clearUserProgramStarted();
            RobotContainer container = new RobotContainer();
            RobotState.observeUserProgramStarting(); // until then the robot mode reads as UNKNOWN
            assertNull(container.getAutonomousCommand(), "no auto before one is picked");

            for (int i = 0; i < DISABLED_LOOPS; i++) {
                loop(container);
            }
            checkDashboardPicksTheAuto(container);
            checkStickRightAfterStart(container);
            checkCameraMountCheckWhileDisabled(container);
            checkXButtonNeedsVision(container);
            checkBLock(container);
            for (AllianceStationID station : List.of(AllianceStationID.RED_1, AllianceStationID.BLUE_1)) {
                setAlliance(station);
                loops(container, 2); // the code reads the alliance once per loop
                checkTeleopDriving(container);
                checkBLineAutos(container);
                checkDisableDuringAuto(container);
            }
            checkSysId(container);

            DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            double[] wheelPositionsBeforeAuto =
                    container.getDrive().getWheelRadiusCharacterizationPositions();
            Command auto = TestAutos.driveForwardTimed(container.getDrive());
            assertNotNull(auto);
            Scheduler.getDefault().schedule(auto);
            for (int i = 0; i < AUTO_LOOPS; i++) {
                loop(container);
            }
            assertTrue(
                    Scheduler.getDefault().isScheduledOrRunning(auto),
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
                    Scheduler.getDefault().isScheduledOrRunning(auto),
                    "the timed auto should have ended at its " + TestAutos.TIMED_SECONDS + " s timeout");

            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            Scheduler.getDefault().cancelAll();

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
        } finally {
            LoggedTunableNumber.setTuningMode(false);
            Scheduler.getDefault().cancelAll();
            Logger.end();
            SimHooks.resumeTiming();
        }
    }
}
