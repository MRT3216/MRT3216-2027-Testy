// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotSame;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import java.util.Map;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Consumer;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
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

    /** Puts the enabled robot somewhere, with its position confirmed by the cameras. */
    @FunctionalInterface
    interface PlaceRobot {
        void run() throws InterruptedException;
    }

    /** More than any turn or slide left over when the robot should be standing still. */
    private static final double STILL_DEGREES = 3.0;

    private static final double STILL_METERS = 0.05;

    private final SwerveDrive drive;
    private final Loops loops;
    private final XboxControllerSim driver = new XboxControllerSim(0);

    /** How often a drive to a tag started, and how many loops one has driven the robot. */
    private final AtomicInteger tagDrivesStarted = new AtomicInteger();

    private final AtomicInteger tagDriveLoops = new AtomicInteger();

    DriverControlsSim(SwerveDrive drive, Loops loops) {
        this.drive = drive;
        this.loops = loops;
        CommandScheduler.getInstance().onCommandInitialize(countTagDrives(tagDrivesStarted));
        CommandScheduler.getInstance().onCommandExecute(countTagDrives(tagDriveLoops));
    }

    private static Consumer<Command> countTagDrives(AtomicInteger count) {
        return command -> {
            if (command instanceof DriveToPose) {
                count.incrementAndGet();
            }
        };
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
        sticks(0.8, 0.8, 0.9);
        loops.run(20);
        Pose2d after = drive.getPose();
        sticks(0.0, 0.0, 0.0);
        loops.run(20);
        return new double[] {
            Math.abs(after.getRotation().minus(before.getRotation()).getDegrees()),
            after.getTranslation().getDistance(before.getTranslation())
        };
    }

    /** The sticks do nothing for the rest of auto once the auto has finished, or if there was none. */
    void checkSticksDoNothingInAuto() throws InterruptedException {
        for (boolean anAutoRan : new boolean[] {false, true}) {
            robot(RobotMode.AUTONOMOUS, true);
            if (anAutoRan) {
                CommandScheduler.getInstance().schedule(Commands.runOnce(() -> {}, drive));
            }
            loops.run(20); // the auto is over, if there was one, and the robot has stopped
            assertSticksDoNothing(anAutoRan ? "after an auto" : "with no auto");
            robot(RobotMode.AUTONOMOUS, false);
        }
        robot(RobotMode.TELEOPERATED, true);
        double[] moved = pushBothSticks();
        assertTrue(moved[1] > STILL_METERS, "in teleop the sticks drive again, moved " + moved[1]);
        assertTrue(moved[0] > STILL_DEGREES, "in teleop the sticks turn again, turned " + moved[0]);
        robot(RobotMode.TELEOPERATED, false);
    }

    private void assertSticksDoNothing(String when) throws InterruptedException {
        for (double[] push :
                new double[][] {{1.0, 0.0, 0.0}, {0.0, 1.0, 0.0}, {0.0, 0.0, 1.0}, {-1.0, -1.0, -1.0}}) {
            Pose2d before = drive.getPose();
            sticks(push[0], push[1], push[2]);
            loops.run(20);
            Pose2d after = drive.getPose();
            String name = "in auto " + when + ", sticks away " + push[0] + ", left " + push[1] + ", turn " + push[2];
            double moved = after.getTranslation().getDistance(before.getTranslation());
            assertTrue(moved < STILL_METERS, name + ": moved " + moved + " m");
            double turned = Math.abs(after.getRotation().minus(before.getRotation()).getDegrees());
            assertTrue(turned < STILL_DEGREES, name + ": turned " + turned + " degrees");
        }
        sticks(0.0, 0.0, 0.0);
        loops.run(3);
    }

    /**
     * Menu held since auto does not reset the heading in teleop, however long it is held. A new press
     * does. Call on the blue alliance with the cameras off.
     */
    void checkMenuHeldSinceAuto() throws InterruptedException {
        Rotation2d turned = Rotation2d.fromDegrees(138.0);
        robot(RobotMode.AUTONOMOUS, true);
        setHeading(turned);
        driver.setMenuButton(true);
        driver.notifyNewData();
        loops.run(3);
        robot(RobotMode.TELEOPERATED, true);
        loops.run(60);
        assertHeading(turned, "Menu held since auto, 1.2 s into teleop");
        driver.setMenuButton(false);
        driver.notifyNewData();
        loops.run(3);
        holdMenu(27);
        assertHeading(Rotation2d.ZERO, "Menu pressed again in teleop");
        robot(RobotMode.TELEOPERATED, false);
    }

    /**
     * A Menu hold that starts while disabled and goes on into auto does not reset the heading, in auto
     * or in the teleop after it. Call on the blue alliance with the cameras off.
     */
    void checkMenuHeldIntoAuto() throws InterruptedException {
        Rotation2d turned = Rotation2d.fromDegrees(138.0);
        robot(RobotMode.AUTONOMOUS, false);
        setHeading(turned);
        driver.setMenuButton(true);
        driver.notifyNewData();
        loops.run(15); // 0.3 s, so the half second ends in auto
        robot(RobotMode.AUTONOMOUS, true);
        loops.run(40);
        assertHeading(turned, "Menu held from disabled into auto");
        robot(RobotMode.TELEOPERATED, true);
        loops.run(40);
        assertHeading(turned, "Menu held from disabled through auto into teleop");
        button(driver::setMenuButton, false);
        robot(RobotMode.TELEOPERATED, false);
    }

    /**
     * A Menu reset ends A, B or X until that button is pressed again (see the README).
     *
     * @param placeInFrontOfTag puts the enabled robot where X drives to a tag
     */
    void checkMenuEndsTheHeldButton(PlaceRobot placeInFrontOfTag) throws InterruptedException {
        Map<String, Consumer<Boolean>> buttons =
                Map.of("A", driver::setAButton, "B", driver::setBButton, "X", driver::setXButton);
        for (String name : buttons.keySet()) {
            Consumer<Boolean> button = buttons.get(name);
            robot(RobotMode.TELEOPERATED, true);
            placeInFrontOfTag.run();
            button(button, true);
            Command held = drive.getCurrentCommand();
            assertButtonHasTheDrive(name + " before a heading reset");
            holdMenu(20);
            assertSame(held, drive.getCurrentCommand(), name + " during a short Menu press");
            holdMenu(27);
            assertSticksDrive(name + " still held after a heading reset");
            loops.run(20);
            assertSticksDrive(name + " still held 0.4 s after a heading reset");
            button(button, false);
            placeInFrontOfTag.run();
            button(button, true);
            assertButtonHasTheDrive(name + " pressed again after a heading reset");
            button(button, false);
        }
        robot(RobotMode.TELEOPERATED, false);
    }

    /**
     * A, B, X and Menu leave a running auto alone. Held on into teleop, with no disabled time between,
     * A and B then work, and X still needs a new press.
     *
     * @param placeInFrontOfTag puts the enabled robot where X drives to a tag
     */
    void checkButtonsDuringAuto(PlaceRobot placeInFrontOfTag) throws InterruptedException {
        Map<String, Consumer<Boolean>> buttons =
                Map.of(
                        "A", driver::setAButton,
                        "B", driver::setBButton,
                        "X", driver::setXButton,
                        "Menu", driver::setMenuButton);
        for (String name : buttons.keySet()) {
            Consumer<Boolean> button = buttons.get(name);
            robot(RobotMode.TELEOPERATED, true);
            placeInFrontOfTag.run();
            Command auto = Commands.idle(drive);
            CommandScheduler.getInstance().schedule(auto);
            robot(RobotMode.AUTONOMOUS, true);
            tagDrivesStarted.set(0);

            button(button, true);
            loops.run(30); // longer than the Menu hold
            assertSame(auto, drive.getCurrentCommand(), name + " held in auto: the auto runs on");

            auto.cancel(); // as MrtRobot does when teleop starts
            robot(RobotMode.TELEOPERATED, true);
            if (name.equals("A") || name.equals("B")) {
                assertButtonHasTheDrive(name + " held since auto");
            } else {
                assertSticksDrive(name + " held since auto");
            }
            button(button, false);
            assertEquals(0, tagDrivesStarted.get(), name + " held since auto: drives to a tag");
        }
        // The same spot, so nothing but auto kept X from driving above.
        placeInFrontOfTag.run();
        button(driver::setXButton, true);
        assertTrue(drivingToATag(), "X pressed again in teleop");
        button(driver::setXButton, false);
        robot(RobotMode.TELEOPERATED, false);
    }

    /**
     * A and B work when they were already down as the robot was enabled; X needs a new press.
     *
     * @param placeInFrontOfTag puts the enabled robot where X drives to a tag
     */
    void checkButtonsHeldBeforeEnable(PlaceRobot placeInFrontOfTag) throws InterruptedException {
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

            robot(RobotMode.UTILITY, true);
            button(button, true);
            assertButtonHasTheDrive(name + " in Utility mode");
            button(button, false);
        }

        // X drives the robot by itself, so enabling must never start it.
        robot(RobotMode.TELEOPERATED, true);
        placeInFrontOfTag.run();
        button(driver::setXButton, true);
        assertButtonHasTheDrive("X in front of a tag, so only enabling differs below");
        button(driver::setXButton, false);
        robot(RobotMode.TELEOPERATED, false);
        button(driver::setXButton, true);
        tagDrivesStarted.set(0);
        robot(RobotMode.TELEOPERATED, true);
        assertSticksDrive("X held since before teleop");
        assertEquals(0, tagDrivesStarted.get(), "X held since before teleop: drives started");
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
                // Before a match the robot sits disabled in auto mode: Menu must work there.
                robot(enabled ? RobotMode.TELEOPERATED : RobotMode.AUTONOMOUS, enabled);
                setHeading(turned);
                loops.run(3);

                holdMenu(10);
                assertHeading(turned, where + ", 0.2 s press");
                holdMenu(24);
                assertHeading(turned, where + ", 0.48 s press");
                for (int tap = 0; tap < 4; tap++) {
                    holdMenu(10);
                }
                assertHeading(turned, where + ", several short presses in a row");

                holdMenu(27);
                assertHeading(awayFromDriver, where + ", 0.54 s hold");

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

    /** One way to push the sticks, and the way the robot should then go. */
    private record Push(String name, double away, double left, double turnLeft) {}

    private boolean drivingToATag() {
        return drive.getCurrentCommand() instanceof DriveToPose;
    }

    /** Checks that for the next 0.4 s the robot goes the way the sticks are pushed. */
    private void assertFollows(Push push) throws InterruptedException {
        Pose2d before = drive.getPose();
        loops.run(20);
        Pose2d after = drive.getPose();
        double turned = after.getRotation().minus(before.getRotation()).getDegrees();
        Translation2d moved = after.getTranslation().minus(before.getTranslation());
        if (push.turnLeft() != 0.0) {
            assertTrue(
                    turned * Math.signum(push.turnLeft()) > STILL_DEGREES,
                    push.name() + ": turned " + turned + " degrees");
        } else {
            // On the blue alliance, away from the driver is +X and left is +Y.
            double along =
                    (moved.getX() * push.away() + moved.getY() * push.left())
                            / Math.hypot(push.away(), push.left());
            assertTrue(along > STILL_METERS, push.name() + ": moved " + along + " m that way");
        }
    }

    /**
     * A stick pushed past halfway ends the X drive at once, and X has to be pressed again to restart
     * it. Call on the blue alliance with the cameras on.
     *
     * @param placeInFrontOfTag puts the enabled robot where X drives to a tag
     */
    void checkFirmPushCancelsTheDriveToATag(PlaceRobot placeInFrontOfTag) throws InterruptedException {
        robot(RobotMode.TELEOPERATED, true);
        for (Push push :
                List.of(
                        new Push("away", 0.53, 0.0, 0.0),
                        new Push("toward the driver", -0.53, 0.0, 0.0),
                        new Push("left", 0.0, 0.53, 0.0),
                        new Push("right", 0.0, -0.53, 0.0),
                        // Neither axis is past halfway, but the stick is (0.57 from center).
                        new Push("diagonal", 0.4, 0.4, 0.0),
                        new Push("turn left", 0.0, 0.0, 0.53),
                        new Push("turn right", 0.0, 0.0, -0.53))) {
            String name = "stick pushed " + push.name();
            placeInFrontOfTag.run();
            button(driver::setXButton, true);
            assertTrue(drivingToATag(), name + ": X drives to the tag first");

            // Not quite halfway, and the stick axis that does nothing, are not a firm push.
            sticks(0.8 * push.away(), 0.8 * push.left(), 0.8 * push.turnLeft());
            driver.setRightY(0.9);
            driver.notifyNewData();
            loops.run(10);
            driver.setRightY(0.0);
            assertTrue(drivingToATag(), name + " less than halfway: X keeps driving");

            int before = tagDriveLoops.get();
            sticks(push.away(), push.left(), push.turnLeft());
            loops.run(1);
            assertEquals(before, tagDriveLoops.get(), name + ": loops the tag drive still ran");
            assertSticksDrive(name);
            ChassisVelocities commanded = drive.getCommandedFieldVelocities();
            assertEquals(0.0, Math.hypot(commanded.vx, commanded.vy), 1e-6, name + ": stops first");
            assertEquals(0.0, commanded.omega, 1e-6, name + ": stops turning first");
            loops.run(1);
            commanded = drive.getCommandedFieldVelocities();
            double asked =
                    commanded.vx * push.away() + commanded.vy * push.left() + commanded.omega * push.turnLeft();
            assertTrue(asked > 0.0, name + ": the next loop does what the stick asks");
            assertFollows(push);
            sticks(0.0, 0.0, 0.0);
            loops.run(10);
            assertSticksDrive(name + ", then let go with X still held");

            button(driver::setXButton, false);
            placeInFrontOfTag.run();
            button(driver::setXButton, true);
            assertTrue(drivingToATag(), name + ": pressing X again drives to the tag");
            button(driver::setXButton, false);

            // Already pushed when X is pressed: the drive never starts, not even for one loop.
            placeInFrontOfTag.run();
            tagDrivesStarted.set(0);
            sticks(push.away(), push.left(), push.turnLeft());
            loops.run(1);
            button(driver::setXButton, true);
            assertSticksDrive(name + " before X is pressed");
            sticks(0.0, 0.0, 0.0);
            loops.run(10);
            assertSticksDrive(name + " before X, then let go with X still held");
            assertEquals(0, tagDrivesStarted.get(), name + " before X is pressed: drives started");
            button(driver::setXButton, false);
        }

        // Exactly halfway is not past it.
        placeInFrontOfTag.run();
        button(driver::setXButton, true);
        sticks(0.5, 0.0, 0.5);
        loops.run(3);
        assertTrue(drivingToATag(), "both sticks exactly halfway: X keeps driving");
        sticks(0.0, 0.0, 0.0);
        button(driver::setXButton, false);
        robot(RobotMode.TELEOPERATED, false);
    }
}
