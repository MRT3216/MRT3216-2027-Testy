// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.constants;

import static org.wpilib.units.Units.MetersPerSecond;

import com.pathplanner.lib.config.PIDConstants;
import frc.robot.generated.TunerConstants;
import org.mrt3216.lib.drive.DriveCommands;
import org.mrt3216.lib.drive.SwerveConfig;
import org.wpilib.math.system.DCMotor;

/** Testy's drivetrain settings that are not in the Tuner X file. */
public final class DriveConstants {
    private DriveConstants() {}

    /**
     * Drive and steer motors. CONFIRM: Testy is assumed to have Kraken X60s (FOC). Change to
     * {@code DCMotor.getFalcon500Foc(1)} if it has Falcons; this only affects sim and PathPlanner.
     */
    public static final DCMotor DRIVE_MOTOR = DCMotor.getKrakenX60Foc(1);

    public static final DCMotor STEER_MOTOR = DCMotor.getKrakenX60Foc(1);

    /**
     * CONFIRM: robot mass with bumpers and battery, in kg. Placeholder from the AdvantageKit
     * template until Testy is weighed.
     */
    public static final double ROBOT_MASS_KG = 74.088;

    /** CONFIRM: moment of inertia, kg*m^2. Placeholder from the AdvantageKit template. */
    public static final double ROBOT_MOI = 6.883;

    /** Wheel coefficient of friction (PathPlanner default for new tread). */
    public static final double WHEEL_COF = 1.2;

    /** Odometry sample rate. 250 Hz on a CAN FD bus (CANivore), 100 Hz on plain CAN. */
    public static final double ODOMETRY_FREQUENCY_HZ = 250.0;

    /** Whether the drivetrain's CAN bus is CAN FD. The "Drivetrain" CANivore is. */
    public static final boolean CAN_FD = true;

    /** PathPlanner path-following gains (from the 2025 Testy code). */
    public static final PIDConstants PATH_TRANSLATION_PID = new PIDConstants(10.0, 0.0, 0.0);

    public static final PIDConstants PATH_ROTATION_PID = new PIDConstants(7.0, 0.0, 0.0);

    /**
     * TRIAL: BLine gains, set in simulation, not on a robot. BLine has no motion profile: it brakes
     * at {@code kP * speed}, so translation kP times the path's top speed must stay under its
     * acceleration limit ({@code deploy/autos/config.json}) or the robot overshoots the end.
     */
    public static final double PATH_TRANSLATION_KP = 3.0;

    public static final double PATH_ROTATION_KP = 3.0;
    public static final double PATH_CROSS_TRACK_KP = 2.0;

    /** Teleop joystick settings: deadband 0.1 as on the 2025 robot. */
    public static final DriveCommands.TeleopConfig TELEOP = DriveCommands.TeleopConfig.defaults();

    /** Everything the lib's {@code SwerveDrive} needs, built from Tuner X constants. */
    public static final SwerveConfig CONFIG =
            new SwerveConfig(
                    TunerConstants.kCANBus,
                    TunerConstants.kPigeonId,
                    TunerConstants.pigeonConfigs,
                    TunerConstants.FrontLeft,
                    TunerConstants.FrontRight,
                    TunerConstants.BackLeft,
                    TunerConstants.BackRight,
                    TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
                    ODOMETRY_FREQUENCY_HZ,
                    CAN_FD,
                    ROBOT_MASS_KG,
                    ROBOT_MOI,
                    WHEEL_COF,
                    DRIVE_MOTOR,
                    PATH_TRANSLATION_PID,
                    PATH_ROTATION_PID);
}
