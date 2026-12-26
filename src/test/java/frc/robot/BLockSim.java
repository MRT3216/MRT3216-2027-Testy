// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Consumer;
import org.mrt3216.lib.drive.SwerveDrive;
import org.wpilib.command3.Command;
import org.wpilib.hardware.hal.RobotMode;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.simulation.XboxControllerSim;

/**
 * B held keeps the wheels locked whatever else is pressed, checked on the simulated robot. {@link
 * RobotSimTest} calls this, because only one {@link RobotContainer} can be built per JVM.
 */
final class BLockSim {
    /** Runs this many 20 ms robot loops. */
    @FunctionalInterface
    interface Loops {
        void run(int count) throws InterruptedException;
    }

    private static final List<String> LOCK = List.of("X Lock");
    private static final List<String> STICKS = List.of("Joystick Drive");

    private static final double STICK = 0.6;
    /** More than any slide left over when the robot should be standing still. */
    private static final double STILL_METERS = 0.05;

    private static final double STILL_DEGREES = 3.0;

    private final SwerveDrive drive;
    private final Loops loops;
    private final XboxControllerSim driver = new XboxControllerSim(0);

    BLockSim(SwerveDrive drive, Loops loops) {
        this.drive = drive;
        this.loops = loops;
    }

    /**
     * Holds B, pushes the stick and taps every other button that takes the drive. Call with the robot
     * where X would drive to a tag, with its position confirmed.
     */
    void check() throws InterruptedException {
        DriverStationSim.setRobotMode(RobotMode.TELEOPERATED);
        DriverStationSim.setEnabled(true);
        DriverStationSim.notifyNewData();
        loops.run(3);

        button(driver::setBButton, true, 5);
        driver.setLeftY(-STICK);
        Pose2d start = drive.getPose();

        Map<String, Consumer<Boolean>> others = new LinkedHashMap<>();
        others.put("A", driver::setAButton);
        others.put("X", driver::setXButton);
        others.put("Menu", driver::setMenuButton);
        for (String name : others.keySet()) {
            button(others.get(name), true, 25);
            assertLocked(start, "B held, " + name + " pressed");
            button(others.get(name), false, 25);
            assertLocked(start, "B held, " + name + " let go");
        }

        // The other way round: B takes the drive from a button that is already held.
        button(driver::setBButton, false, 3);
        driver.setLeftY(0.0);
        for (String name : new String[] {"A", "X"}) {
            button(others.get(name), true, 3);
            button(driver::setBButton, true, 10);
            assertEquals(LOCK, running(), "B pressed while " + name + " is held");
            button(driver::setBButton, false, 3);
            assertEquals(STICKS, running(), name + " still held after B: sticks");
            button(others.get(name), false, 3);
        }

        // Letting go of B gives everything back.
        driver.setLeftY(-STICK);
        Pose2d released = drive.getPose();
        button(driver::setAButton, false, 20);
        assertEquals(STICKS, running(), "B let go: the sticks drive");
        double moved = distance(released);
        assertTrue(moved > 4 * STILL_METERS, "B let go: the robot moved only " + moved + " m");
        driver.setLeftY(0.0);
        button(driver::setAButton, true, 3);
        assertEquals("Hold Nearest 45", running().getFirst(), "B let go: A works again");
        button(driver::setAButton, false, 3);

        DriverStationSim.setEnabled(false);
        DriverStationSim.notifyNewData();
        loops.run(2);
    }

    private void button(Consumer<Boolean> button, boolean held, int loopCount)
            throws InterruptedException {
        button.accept(held);
        driver.notifyNewData();
        loops.run(loopCount);
    }

    private List<String> running() {
        return drive.getRunningCommands().stream().map(Command::name).toList();
    }

    private double distance(Pose2d from) {
        return drive.getPose().getTranslation().getDistance(from.getTranslation());
    }

    private void assertLocked(Pose2d start, String when) {
        double moved = distance(start);
        assertTrue(moved < STILL_METERS, when + ": the robot moved " + moved + " m");
        double turned = drive.getPose().getRotation().minus(start.getRotation()).getDegrees();
        assertEquals(0.0, turned, STILL_DEGREES, when + ": degrees turned");
        assertEquals(LOCK, running(), when + ": the lock keeps the drive");
    }
}
