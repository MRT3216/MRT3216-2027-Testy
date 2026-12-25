// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Map;
import java.util.function.Consumer;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/**
 * What the driver's buttons do, checked on the simulated robot. {@link RobotSimTest} calls these,
 * because only one {@link RobotContainer} can be built per JVM.
 */
final class DriverControlsSim {
    /** Runs this many 20 ms robot loops. */
    @FunctionalInterface
    interface Loops {
        void run(int count) throws InterruptedException;
    }

    /** More than any turn or slide left over when the robot should be standing still. */
    private static final double STILL_DEGREES = 3.0;

    private static final double STILL_METERS = 0.05;

    private final SwerveDrive drive;
    private final Loops loops;
    private final XboxControllerSim driver = new XboxControllerSim(0);

    DriverControlsSim(SwerveDrive drive, Loops loops) {
        this.drive = drive;
        this.loops = loops;
    }

    private void robot(RobotMode mode, boolean enabled) throws InterruptedException {
        DriverStationSim.setRobotMode(mode);
        DriverStationSim.setEnabled(enabled);
        DriverStationSim.notifyNewData();
        loops.run(3);
    }

    private void button(Consumer<Boolean> button, boolean held) throws InterruptedException {
        button.accept(held);
        driver.notifyNewData();
        loops.run(3);
    }

    /** Pushes the sticks as the driver sees them: away, to the left and turning left are positive. */
    private void sticks(double away, double left, double turnLeft) {
        driver.setLeftY(-away);
        driver.setLeftX(-left);
        driver.setRightX(-turnLeft);
        driver.notifyNewData();
    }

    private void assertSticksDrive(String when) {
        assertSame(drive.getDefaultCommand(), drive.getCurrentCommand(), when + ": the sticks drive");
    }

    private void assertButtonHasTheDrive(String when) {
        assertNotSame(drive.getDefaultCommand(), drive.getCurrentCommand(), when + ": no stick drive");
        assertTrue(drive.getCurrentCommand() != null, when + ": the button's command runs");
    }

    /** The robot's turn in degrees and distance in meters while both sticks are pushed for 0.4 s. */
    private double[] pushBothSticks() throws InterruptedException {
        Pose2d before = drive.getPose();
        sticks(0.8, 0.0, 0.9);
        loops.run(20);
        Pose2d after = drive.getPose();
        sticks(0.0, 0.0, 0.0);
        loops.run(20);
        return new double[] {
            Math.abs(after.getRotation().minus(before.getRotation()).getDegrees()),
            after.getTranslation().getDistance(before.getTranslation())
        };
    }

    /** A and B work when they were already down as the robot was enabled; X needs a new press. */
    void checkButtonsHeldBeforeEnable() throws InterruptedException {
        Map<String, Consumer<Boolean>> holdButtons =
                Map.of("A", driver::setAButton, "B", driver::setBButton);
        for (String name : holdButtons.keySet()) {
            Consumer<Boolean> button = holdButtons.get(name);

            robot(RobotMode.TELEOPERATED, false);
            button(button, true);
            robot(RobotMode.TELEOPERATED, true);
            assertButtonHasTheDrive(name + " held since before teleop");
            loops.run(40); // A first turns the robot to the nearest 45 degrees
            double[] moved = pushBothSticks();
            assertTrue(moved[0] < STILL_DEGREES, name + " holds the heading, turned " + moved[0]);
            if (name.equals("B")) {
                assertTrue(moved[1] < STILL_METERS, "B holds the robot still, moved " + moved[1]);
            } else {
                assertTrue(moved[1] > STILL_METERS, "A still lets the robot drive, moved " + moved[1]);
            }
            button(button, false);
            assertSticksDrive(name + " let go");
            moved = pushBothSticks();
            assertTrue(moved[0] > STILL_DEGREES, "test setup: the turn stick turns, " + moved[0]);

            // Straight from auto to teleop, with no disabled time between.
            robot(RobotMode.TELEOPERATED, false);
            robot(RobotMode.AUTONOMOUS, true);
            button(button, true);
            assertSticksDrive(name + " in auto takes nothing over");
            robot(RobotMode.TELEOPERATED, true);
            assertButtonHasTheDrive(name + " held since auto");
            button(button, false);

            robot(RobotMode.UTILITY, true);
            button(button, true);
            assertButtonHasTheDrive(name + " in Utility mode");
            button(button, false);
        }

        // X drives the robot by itself, so enabling must never start it.
        robot(RobotMode.TELEOPERATED, false);
        button(driver::setXButton, true);
        robot(RobotMode.TELEOPERATED, true);
        assertSticksDrive("X held since before teleop");
        button(driver::setXButton, false);
        button(driver::setXButton, true);
        assertButtonHasTheDrive("X pressed again");
        button(driver::setXButton, false);
        robot(RobotMode.TELEOPERATED, false);
    }

    private void setHeading(Rotation2d heading) {
        drive.setPose(new Pose2d(drive.getPose().getTranslation(), heading));
    }

    private void holdMenu(int loopCount) throws InterruptedException {
        driver.setMenuButton(true);
        driver.notifyNewData();
        loops.run(loopCount);
        driver.setMenuButton(false);
        driver.notifyNewData();
        loops.run(3);
    }

    private void assertHeading(Rotation2d expected, String when) {
        double off = drive.getRotation().minus(expected).getDegrees();
        assertEquals(0.0, off, STILL_DEGREES, when + ": degrees off the expected heading");
    }

    /**
     * Menu resets the heading only after half a second, once per hold, on both alliances, enabled and
     * disabled. The cameras must be off, so nothing else moves the heading.
     */
    void checkMenuNeedsAHold() throws InterruptedException {
        for (AllianceStationID station :
                new AllianceStationID[] {AllianceStationID.RED_1, AllianceStationID.BLUE_1}) {
            DriverStationSim.setAllianceStationId(station);
            Rotation2d awayFromDriver =
                    station == AllianceStationID.RED_1 ? Rotation2d.PI : Rotation2d.ZERO;
            Rotation2d turned = awayFromDriver.plus(Rotation2d.fromDegrees(138.0));
            for (boolean enabled : new boolean[] {false, true}) {
                String where = station + (enabled ? " enabled" : " disabled");
                robot(RobotMode.TELEOPERATED, enabled);
                setHeading(turned);
                loops.run(3);

                holdMenu(10);
                assertHeading(turned, where + ", 0.2 s press");
                holdMenu(22);
                assertHeading(turned, where + ", 0.44 s press");
                for (int tap = 0; tap < 4; tap++) {
                    holdMenu(10);
                }
                assertHeading(turned, where + ", several short presses in a row");

                holdMenu(30);
                assertHeading(awayFromDriver, where + ", 0.6 s hold");

                setHeading(turned);
                driver.setMenuButton(true);
                driver.notifyNewData();
                loops.run(30);
                assertHeading(awayFromDriver, where + ", still held after 0.6 s");
                setHeading(turned);
                holdMenu(60);
                assertHeading(turned, where + ", held on after the reset: no second reset");
            }
        }
        robot(RobotMode.TELEOPERATED, false);
    }
}
