// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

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
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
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
                "Menu while red is lost"
            })
    void stickForwardDrivesAwayFromTheDrivers(String start, @TempDir Path directory)
            throws IOException, InterruptedException {
        List<String> command = new ArrayList<>();
        command.add(Path.of(System.getProperty("java.home"), "bin", "java").toString());
        String libraryPath = System.getProperty("java.library.path");
        if (libraryPath != null) {
            command.add("-Djava.library.path=" + libraryPath);
        }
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
            container = new RobotContainer();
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
                            -1.0, container.getDrive().getRotation().getCos(), 0.01, "still the heading for red");
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "blue" -> {
                    disabledOn(AllianceStationID.BLUE_1);
                    stickForwardDrivesTowardTheFront();
                }
                case "red known late" -> {
                    SwerveDrive drive = container.getDrive();
                    drive.setPose(new Pose2d(3.0, 2.0, Rotation2d.ZERO));
                    driver.setMenuButton(true); // sets the heading for blue, the alliance is unknown
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.UNKNOWN);
                    driver.setMenuButton(false);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.BLUE_1);
                    disabledOn(AllianceStationID.RED_2);
                    assertEquals(3.0, drive.getPose().getX(), 0.01, "X stays");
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
                    // MrtRobot.autonomousInit() asks for the auto, then starts it, all before the scheduler.
                    container.getAutonomousCommand();
                    assertEquals(-1.0, drive.getRotation().getCos(), 0.01, "set before the auto starts");
                    drive.setPose(new Pose2d(3.0, 2.0, Rotation2d.CCW_90DEG)); // as an auto sets its start
                    loops(DISABLED_LOOPS);
                    assertEquals(1.0, drive.getRotation().getSin(), 0.01, "the auto's own start stays");
                }
                case "Menu while red is lost" -> {
                    SwerveDrive drive = container.getDrive();
                    disabledOn(AllianceStationID.RED_1);
                    driver.setMenuButton(true);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.UNKNOWN);
                    assertEquals(1.0, drive.getRotation().getCos(), 0.01, "Menu set the heading for blue");
                    driver.setMenuButton(false);
                    driver.notifyNewData();
                    disabledOn(AllianceStationID.RED_1);
                    stickForwardDrivesTowardTheFront();
                }
                default -> throw new IllegalArgumentException(start);
            }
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

        private void disabledOn(AllianceStationID station) {
            DriverStationSim.setEnabled(false);
            DriverStationSim.setAllianceStationId(station);
            DriverStationSim.notifyNewData();
            loops(DISABLED_LOOPS);
        }

        private void loops(int count) {
            for (int i = 0; i < count; i++) {
                CommandScheduler.getInstance().run();
                container.periodic();
                SimHooks.stepTiming(LOOP_SECONDS);
            }
        }
    }
}
