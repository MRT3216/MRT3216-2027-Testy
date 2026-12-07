// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Based on the AdvantageKit templates, Copyright (c) 2021-2026 Littleton Robotics.
// Use of this source code is governed by a BSD license that can be found in the
// AdvantageKit-License.md file at the root directory of this project.

package frc.robot;

import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.mrt3216.lib.util.LoggedTracer;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.hardware.hal.AllianceStationID;
import org.wpilib.simulation.DriverStationSim;
import org.wpilib.system.RobotController;

/** Robot lifecycle: sets up AdvantageKit logging, then hands off to {@link RobotContainer}. */
public class Robot extends LoggedRobot {
    private Command autonomousCommand;
    private final RobotContainer robotContainer;

    public Robot() {
        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        // Record which controller this is, and warn if it is not Testy's (alert only, never stops)
        String serial = "";
        if (Constants.currentMode == Constants.Mode.REAL) {
            serial = RobotController.getSerialNumber();
            Logger.recordMetadata("RobotSerial", serial);
        }

        // Set up data receivers and replay source
        switch (Constants.currentMode) {
            case REAL -> {
                // Log to a USB stick if one is plugged in, and publish to NetworkTables
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
            }
            case SIM -> Logger.addDataReceiver(new NT4Publisher());
            case REPLAY -> {
                // Run as fast as possible through a log picked in AdvantageScope
                setUseTiming(false);
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(
                        new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
            }
        }

        // Start AdvantageKit logger
        Logger.start();

        LoggedTunableNumber.setTuningMode(Constants.tuningMode);
        if (Constants.currentMode == Constants.Mode.REAL) {
            RobotIdentity.checkAndAlert(serial);
        }
        logActiveCommands();

        robotContainer = new RobotContainer();
    }

    /** Logs which commands are running, so AdvantageScope can show them on the timeline. */
    private static void logActiveCommands() {
        Map<String, Integer> commandCounts = new HashMap<>();
        BiConsumer<Command, Boolean> logCommand =
                (Command command, Boolean active) -> {
                    String name = command.getName();
                    int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
                    commandCounts.put(name, count);
                    Logger.recordOutput(
                            "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()), active);
                    Logger.recordOutput("CommandsAll/" + name, count > 0);
                };
        CommandScheduler.getInstance().onCommandInitialize(command -> logCommand.accept(command, true));
        CommandScheduler.getInstance().onCommandFinish(command -> logCommand.accept(command, false));
        CommandScheduler.getInstance().onCommandInterrupt(command -> logCommand.accept(command, false));
    }

    @Override
    public void robotPeriodic() {
        // Times each stage of the loop under LoggedTracer/ (the drive and vision record their own).
        LoggedTracer.reset();
        // Runs the scheduler: polls buttons, runs commands and calls every subsystem's periodic().
        CommandScheduler.getInstance().run();
        LoggedTracer.record("Commands");
        robotContainer.periodic();
        LoggedTracer.record("RobotContainer");
    }

    @Override
    public void disabledInit() {}

    @Override
    public void disabledPeriodic() {}

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        // Stop the auto when teleop starts.
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}

    /** Utility mode (was Test mode before 2027). */
    @Override
    public void utilityInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void simulationInit() {
        // Start the simulator on Blue 1 so alliance-dependent code has an alliance.
        DriverStationSim.setAllianceStationId(AllianceStationID.BLUE_1);
        DriverStationSim.notifyNewData();
    }

    @Override
    public void simulationPeriodic() {}
}
