// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package org.mrt3216.lib.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertInstanceOf;
import static org.junit.jupiter.api.Assertions.assertSame;
import static org.junit.jupiter.api.Assertions.assertThrows;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import frc.robot.constants.DriveConstants;
import frc.robot.generated.TunerConstants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.function.Executable;
import org.mrt3216.lib.robot.RobotMode;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.RobotState;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.simulation.DriverStationSim;

/**
 * Checks the shared {@link DriveFactory} with Testy's own drivetrain config in the two modes {@code
 * RobotSimTest} does not run: REAL (hardware classes, module order) and REPLAY (no hardware). SIM is
 * covered end to end by {@code RobotSimTest}.
 *
 * <p>In the lib's package, not {@code frc.robot}, because the factory's per-mode parts are
 * package-private. No test here opens a CAN device: IDs, inversions and encoder offsets still need
 * the on-robot check.
 */
class TestyDriveFactoryTest {
    private static final SwerveConfig CONFIG = DriveConstants.CONFIG;

    @BeforeAll
    static void initHal() {
        HAL.initialize();
    }

    /** Remembers the modules the factory asks for, in order, and builds them without hardware. */
    private static final class RecordingParts implements DriveFactory.Parts {
        final List<SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>>
                modules = new ArrayList<>();

        @Override
        public GyroIO gyro(SwerveConfig config) {
            return new GyroIO() {};
        }

        @Override
        public CanBusIO canBus(SwerveConfig config) {
            return new CanBusIO() {};
        }

        @Override
        public ModuleIO module(
                SwerveConfig config,
                SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
                        constants) {
            modules.add(constants);
            return new ModuleIO() {};
        }
    }

    /** {@code build} is the same for every mode, so this order is the one REAL uses. */
    @Test
    void modulesAreBuiltFrontLeftFrontRightBackLeftBackRight() {
        RecordingParts parts = new RecordingParts();
        SwerveDrive drive = DriveFactory.build(CONFIG, parts);
        try {
            assertEquals(4, parts.modules.size());
            assertSame(TunerConstants.FrontLeft, parts.modules.get(0));
            assertSame(TunerConstants.FrontRight, parts.modules.get(1));
            assertSame(TunerConstants.BackLeft, parts.modules.get(2));
            assertSame(TunerConstants.BackRight, parts.modules.get(3));

            // The Tuner X names must also match the corners: +x is forward, +y is left.
            assertCorner(parts, 0, 1, 1);
            assertCorner(parts, 1, 1, -1);
            assertCorner(parts, 2, -1, 1);
            assertCorner(parts, 3, -1, -1);
        } finally {
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    private static void assertCorner(RecordingParts parts, int module, int xSign, int ySign) {
        assertEquals(xSign, Math.signum(parts.modules.get(module).LocationX), "module " + module + " x");
        assertEquals(ySign, Math.signum(parts.modules.get(module).LocationY), "module " + module + " y");
    }

    @Test
    void realModePicksTheCanHardwareClasses() {
        DriveFactory.Parts real = DriveFactory.parts(RobotMode.REAL, DriveConstants.STEER_MOTOR);
        assertInstanceOf(CanBusIOPhoenix.class, real.canBus(CONFIG));

        // The gyro and module constructors open CAN devices. With a null config they fail on their
        // first read of it, before any device, and the failure names the class that was picked.
        assertConstructorReached(GyroIOPigeon2.class, () -> real.gyro(null));
        assertConstructorReached(
                ModuleIOTalonFX.class, () -> real.module(null, TunerConstants.FrontLeft));
    }

    private static void assertConstructorReached(Class<?> expected, Executable construct) {
        NullPointerException failure = assertThrows(NullPointerException.class, construct);
        // Any frame, not just the top one: the constructor may check its arguments in a helper.
        assertTrue(
                Arrays.stream(failure.getStackTrace())
                        .anyMatch(
                                frame ->
                                        frame.getClassName().equals(expected.getName())
                                                && frame.getMethodName().equals("<init>")),
                "expected the " + expected.getSimpleName() + " constructor to run");
    }

    @Test
    void replayModeBuildsWithNoHardware() {
        // Every part is the bare interface: nothing overridden, so nothing can touch a device.
        DriveFactory.Parts replay = DriveFactory.parts(RobotMode.REPLAY, DriveConstants.STEER_MOTOR);
        assertBareInterface(GyroIO.class, replay.gyro(CONFIG));
        assertBareInterface(CanBusIO.class, replay.canBus(CONFIG));
        assertBareInterface(ModuleIO.class, replay.module(CONFIG, TunerConstants.FrontLeft));

        // The same call RobotContainer makes. Commanded to drive with the robot enabled, sim wheels
        // move but replay wheels, with no log to replay, must stay still.
        for (double travel : wheelTravelWhenDriven(RobotMode.SIM)) {
            assertTrue(travel > 0.01, "sim wheels should turn, or this check proves nothing");
        }
        for (double travel : wheelTravelWhenDriven(RobotMode.REPLAY)) {
            assertEquals(0.0, travel, 1e-9);
        }
    }

    /** Distance each of the four wheels moves while an enabled robot is told to drive forward. */
    private static double[] wheelTravelWhenDriven(RobotMode mode) {
        SwerveDrive drive = DriveFactory.create(mode, CONFIG, DriveConstants.STEER_MOTOR);
        try {
            DriverStationSim.setRobotMode(org.wpilib.hardware.hal.RobotMode.AUTONOMOUS);
            DriverStationSim.setEnabled(true);
            DriverStationSim.notifyNewData();
            assertTrue(RobotState.isEnabled(), "the robot must be enabled for this check");
            for (int i = 0; i < 25; i++) {
                drive.runVelocity(new ChassisVelocities(1.0, 0.0, 0.0));
                drive.periodic();
            }
            SwerveModulePosition[] positions = drive.getModulePositions();
            assertEquals(4, positions.length);
            return Arrays.stream(positions).mapToDouble(p -> Math.abs(p.distance)).toArray();
        } finally {
            DriverStationSim.setEnabled(false);
            DriverStationSim.notifyNewData();
            CommandScheduler.getInstance().unregisterSubsystem(drive);
        }
    }

    private static void assertBareInterface(Class<?> io, Object part) {
        assertEquals(List.of(io), List.of(part.getClass().getInterfaces()));
        assertEquals(0, part.getClass().getDeclaredMethods().length, io.getSimpleName());
    }
}
