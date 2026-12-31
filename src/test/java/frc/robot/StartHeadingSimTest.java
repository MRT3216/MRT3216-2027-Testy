// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.VisionConstants;
import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import org.junit.jupiter.api.io.TempDir;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.util.GeometryUtil;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.fields.FieldTag;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.SimHooks;
import org.wpilib.simulation.XboxControllerSim;

/**
 * Starts teleop with no auto before it, on the whole simulated robot, and pushes the stick forward.
 * The robot stands with its front away from its drivers and nobody turns it, so it has to drive
 * toward its own front.
 *
 * <p>That is checked with the speed the wheels measure, relative to the robot. The simulator's own
 * position can't show the fault: a pose reset moves the simulated robot too, so a wrong heading
 * looks right there.
 *
 * <p>Each case runs in its own JVM, because only one {@link RobotContainer} can be built per JVM.
 */
class StartHeadingSimTest {
    private static final double LOOP_SECONDS = 0.02;
    private static final int DISABLED_LOOPS = 5;
    private static final int DRIVE_LOOPS = 25;
    private static final double STICK = 0.6;
    /** A pose no camera can confirm: vision poses off the field are rejected. */
    private static final Pose2d OFF_THE_FIELD = new Pose2d(-12.0, 2.0, Rotation2d.CCW_90DEG);
    /** Facing away from the blue drivers: X points toward their wall. For red it is 0. */
    private static final Rotation2d AWAY_FROM_BLUE = Rotation2d.PI;
    /** Slower than this is not driving. */
    private static final double DRIVING_METERS_PER_SEC = 0.5;

    private static final long TIMEOUT_SECS = 120;
    private static final String PASSED = "start heading check passed";

    @ParameterizedTest
    @ValueSource(
            strings = {
                "red",
                "blue",
                "red known late",
                "red first seen when teleop starts",
                "red first seen when auto starts",
                "Menu while red is lost",
                "red arrives while driving",
                "red arrives after an enable",
                "red arrives after an auto set the heading",
                "red arrives during a blue-start auto, then teleop",
                "red arrives after a camera confirmed the heading",
                "red arrives while disabled after a camera confirmed the heading",
                "red arrives while A is held"
            })
    void stickForwardDrivesAwayFromTheDrivers(String start, @TempDir Path directory)
            throws IOException, InterruptedException {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
        // Commands v3 needs these two; Gradle passes them to every other test.
        command.add("--add-opens=java.base/jdk.internal.vm=ALL-UNNAMED");
        command.add("--add-opens=java.base/java.lang=ALL-UNNAMED");
        command.addAll(
                List.of(
                        "-cp",
                        System.getProperty("java.class.path"),
                        StartHeadingSimTest.class.getName(),
                        start));
        Path output = directory.resolve("output.txt");
        Process process =
                new ProcessBuilder(command)
                        .redirectErrorStream(true)
                        .redirectOutput(output.toFile())
                        .start();
        boolean ended = process.waitFor(TIMEOUT_SECS, TimeUnit.SECONDS);
        if (!ended) {
            process.destroyForcibly().waitFor();
        }
        String text = new String(Files.readAllBytes(output), StandardCharsets.UTF_8);
        assertTrue(ended, "the other JVM did not end:\n" + text);
        assertTrue(text.contains(PASSED), "the check in the other JVM failed:\n" + text);
    }

    /** Runs one case in this JVM and ends it, whatever threads are left. */
    public static void main(String[] args) {
        try {
            new Case().run(args[0]);
            System.out.println(PASSED);
        } catch (Throwable failure) {
            failure.printStackTrace();
        } finally {
            System.out.flush();
            System.err.flush();
            Runtime.getRuntime().halt(0);
        }
    }

    private static final class Case {
        private final XboxControllerSim driver;
        private final RobotContainer container;

        Case() {
            assertTrue(HAL.initialize());
            SimHooks.pauseTiming();
            driver = new XboxControllerSim(0);
            DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
            DriverStationSim.setEnabled(false);
            DriverStationSim.setAllianceStationId(AllianceStationID.UNKNOWN);
            DriverStationSim.notifyNewData();
            // Built before the program has started, as on the robot (see RobotSimTest).
            RobotState.clearUserProgramStarted();
            container = new RobotContainer();
            RobotState.observeUserProgramStarting();
        }

        void run(String start) {
            switch (start) {
                case "red" -> {
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                    // The Driver Station drops out and comes back wrong at first: the heading stays.
                    disabledOn(AllianceStationID.UNKNOWN);
                    disabledOn(AllianceStationID.BLUE_1);
                    assertEquals(
                            1.0, container.getDrive().getRotation().getCos(), 0.01, "still the heading for red");
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "blue" -> {
                    disabledOn(AllianceStationID.BLUE_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "red known late" -> {
                    SwerveDrive drive = container.getDrive();
                    drive.setPose(new Pose2d(-12.0, 2.0, Rotation2d.ZERO)); // off the field: no camera confirms it
                    driver.setMenuButton(true); // sets the heading for blue, the alliance is unknown
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.UNKNOWN);
                    driver.setMenuButton(false);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.BLUE_1);
                    disabledOn(AllianceStationID.RED_2);
                    assertEquals(-12.0, drive.getPose().getX(), 0.01, "X stays");
                    assertEquals(2.0, drive.getPose().getY(), 0.01, "Y stays");
                    stickForwardDrivesTowardTheFront();
                }
                case "red first seen when teleop starts" -> {
                    // As when the robot boots, or its code restarts, while the match is running.
                    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "red first seen when auto starts" -> {
                    SwerveDrive drive = container.getDrive();
                    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
                    DriverStationSim.setEnabled(true);
                    DriverStationSim.notifyNewData();
                    // MrtRobot.autonomousStart() asks for the auto, then starts it, all before the scheduler.
                    container.getAutonomousCommand();
                    assertEquals(1.0, drive.getRotation().getCos(), 0.01, "set before the auto starts");
                    drive.setPose(new Pose2d(3.0, 2.0, Rotation2d.CCW_90DEG)); // as an auto sets its start
                    loops(DISABLED_LOOPS);
                    assertEquals(1.0, drive.getRotation().getSin(), 0.01, "the auto's own start stays");
                }
                case "Menu while red is lost" -> {
                    SwerveDrive drive = container.getDrive();
                    drive.setPose(OFF_THE_FIELD);
                    disabledOn(AllianceStationID.RED_1);
                    driver.setMenuButton(true);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.UNKNOWN);
                    assertEquals(-1.0, drive.getRotation().getCos(), 0.01, "Menu set the heading for blue");
                    driver.setMenuButton(false);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "red arrives while driving" -> {
                    SwerveDrive drive = container.getDrive();
                    // Menu's reset is a guess for blue too: it must not count as one by an auto.
                    drive.setPose(OFF_THE_FIELD);
                    driver.setMenuButton(true);
                    driver.notifyNewData();
                    enabledOn(AllianceStationID.UNKNOWN);
                    driver.setMenuButton(false);
                    driver.setRightX(-STICK); // turn away from the start, so only a turn of 180 fits
                    driver.notifyNewData();
                    loops(DISABLED_LOOPS);
                    driver.setRightX(0.0);
                    driver.setLeftY(-STICK);
                    driver.notifyNewData();
                    loops(DRIVE_LOOPS);
                    Rotation2d before = drive.getRotation();
                    assertTrue(before.minus(AWAY_FROM_BLUE).getDegrees() > 5.0, "test setup: turned to " + before);
                    ChassisVelocities going = drive.getChassisVelocities();
                    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
                    DriverStationSim.notifyNewData();
                    for (int i = 0; i < DRIVE_LOOPS; i++) {
                        loops(1);
                        ChassisVelocities now = drive.getChassisVelocities();
                        assertEquals(going.vx, now.vx, 0.3, "keeps driving the same way");
                        assertEquals(going.vy, now.vy, 0.3, "keeps driving the same way");
                    }
                    assertTurned(before, 180.0);
                }
                case "red arrives after an enable" -> {
                    // An auto that sets no heading, then disabled before the alliance arrives.
                    // Off the field, because at the start position, the field center, a camera sees a tag.
                    container.getDrive().setPose(new Pose2d(OFF_THE_FIELD.getTranslation(), AWAY_FROM_BLUE));
                    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                    DriverStationSim.setEnabled(true);
                    DriverStationSim.notifyNewData();
                    container.getAutonomousCommand(); // as MrtRobot.autonomousStart() does
                    enabledOn(AllianceStationID.UNKNOWN);
                    disabledOn(AllianceStationID.UNKNOWN);
                    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "red arrives after an auto set the heading" -> {
                    SwerveDrive drive = container.getDrive();
                    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                    DriverStationSim.setEnabled(true);
                    DriverStationSim.notifyNewData();
                    container.getAutonomousCommand();
                    // A pose reset, as an auto's first step: before the first loop.
                    Scheduler.getDefault().schedule(resetPose(OFF_THE_FIELD));
                    loops(DISABLED_LOOPS);
                    enabledOn(AllianceStationID.RED_1);
                    assertTurned(Rotation2d.CCW_90DEG, 0.0);
                    assertEquals(OFF_THE_FIELD.getX(), drive.getPose().getX(), 0.01, "the auto's start stays");
                }
                case "red arrives during a blue-start auto, then teleop" -> {
                    SwerveDrive drive = container.getDrive();
                    DriverStationSim.setRobotMode(RobotMode.AUTONOMOUS);
                    DriverStationSim.setEnabled(true);
                    DriverStationSim.notifyNewData();
                    container.getAutonomousCommand();
                    // The alliance is unknown, so the auto sets its start for blue: front away from them.
                    Scheduler.getDefault()
                            .schedule(resetPose(new Pose2d(OFF_THE_FIELD.getTranslation(), AWAY_FROM_BLUE)));
                    loops(DISABLED_LOOPS);
                    enabledOn(AllianceStationID.RED_1);
                    assertTurned(AWAY_FROM_BLUE, 0.0); // not while the auto runs
                    DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
                    stickForwardDrivesTowardTheFront();
                    assertTurned(AWAY_FROM_BLUE, 180.0);
                    assertTrue(drive.getPose().getX() < 0.0, "test setup: still off the field");
                }
                case "red arrives after a camera confirmed the heading" -> {
                    // Menu takes the heading back from this reset, so only a camera can vouch for it.
                    container.getDrive().setPose(spotSeeingATagFacingAwayFromBlue());
                    driver.setMenuButton(true);
                    driver.notifyNewData();
                    enabledOn(AllianceStationID.UNKNOWN);
                    driver.setMenuButton(false);
                    driver.notifyNewData();
                    for (int i = 0; i < DRIVE_LOOPS; i++) {
                        loops(1);
                        sleepForTheCameras();
                    }
                    enabledOn(AllianceStationID.RED_1);
                    assertTurned(AWAY_FROM_BLUE, 0.0);
                }
                case "red arrives while disabled after a camera confirmed the heading" -> {
                    // The robot really stands facing our drivers, or at an angle: the cameras know better.
                    container.getDrive().setPose(spotSeeingATagFacingAwayFromBlue());
                    for (int i = 0; i < DRIVE_LOOPS; i++) {
                        loops(1);
                        sleepForTheCameras();
                    }
                    disabledOn(AllianceStationID.RED_1);
                    assertTurned(AWAY_FROM_BLUE, 0.0);
                }
                case "red arrives while A is held" -> {
                    SwerveDrive drive = container.getDrive();
                    drive.setPose(new Pose2d(OFF_THE_FIELD.getTranslation(), AWAY_FROM_BLUE)); // no camera confirms it
                    driver.setAButton(true);
                    driver.notifyNewData();
                    enabledOn(AllianceStationID.UNKNOWN);
                    DriverStationSim.setAllianceStationId(AllianceStationID.RED_1);
                    DriverStationSim.notifyNewData();
                    for (int i = 0; i < DRIVE_LOOPS; i++) {
                        loops(1);
                        assertEquals(
                                0.0, drive.getChassisVelocities().omega, 0.1, "the robot must not spin by itself");
                    }
                    assertTurned(AWAY_FROM_BLUE, 180.0);
                }
                default -> throw new IllegalArgumentException(start);
            }
        }

        private Command resetPose(Pose2d pose) {
            return container.getDrive().run(co -> container.getDrive().setPose(pose)).named("Reset Pose");
        }

        private void stickForwardDrivesTowardTheFront() {
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            driver.setLeftY(-STICK);
            driver.notifyNewData();
            loops(DRIVE_LOOPS);
            double forward = container.getDrive().getChassisVelocities().vx;
            assertTrue(
                    forward > DRIVING_METERS_PER_SEC,
                    "stick forward must drive the robot toward its front, but it went " + forward + " m/s");
            driver.setLeftY(0.0);
            driver.notifyNewData();
            loops(DRIVE_LOOPS);
        }

        private void assertTurned(Rotation2d before, double degrees) {
            Rotation2d now = container.getDrive().getRotation();
            double error = now.minus(before).minus(Rotation2d.fromDegrees(degrees)).getDegrees();
            assertEquals(0.0, error, 3.0, "turned from " + before + " to " + now);
        }

        /** 2 m in front of a tag that a robot facing away from the blue drivers looks at. */
        private static Pose2d spotSeeingATagFacingAwayFromBlue() {
            for (FieldTag tag : VisionConstants.FIELD.getTags()) {
                Pose2d spot = GeometryUtil.poseInFrontOfTag(tag.getPose(), 2.0, 0.0);
                if (Math.abs(spot.getRotation().minus(AWAY_FROM_BLUE).getDegrees()) < 1.0
                        && Math.abs(spot.getX()) < VisionConstants.FIELD.getFieldLength() / 2.0) {
                    return spot;
                }
            }
            throw new AssertionError("no tag faces the blue wall");
        }

        /** Real time for the simulated cameras' background threads, as in RobotSimTest. */
        private static void sleepForTheCameras() {
            try {
                Thread.sleep(5);
            } catch (InterruptedException e) {
                throw new IllegalStateException(e);
            }
        }

        private void enabledOn(AllianceStationID station) {
            DriverStationSim.setEnabled(true);
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.notifyNewData();
            loops(DISABLED_LOOPS);
        }

        private void disabledOn(AllianceStationID station) {
            DriverStationSim.setEnabled(false);
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.notifyNewData();
            loops(DISABLED_LOOPS);
        }

        private void loops(int count) {
            for (int i = 0; i < count; i++) {
                Scheduler.getDefault().run();
                container.periodic();
                SimHooks.stepTiming(LOOP_SECONDS);
            }
        }
    }
}
