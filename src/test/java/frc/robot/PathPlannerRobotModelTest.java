// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;
import static org.wpilib.units.Units.MetersPerSecond;

import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.RobotConfig;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.TeleopTuning;
import frc.robot.generated.TunerConstants;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.Test;
import org.wpilib.math.system.DCMotor;

/** Guard against updating the robot model in code without updating PathPlanner's GUI settings. */
class PathPlannerRobotModelTest {
    private static final Path SETTINGS = Path.of("src/main/deploy/pathplanner/settings.json");

    /** Lengths agree to 0.1 mm: the PathPlanner app may round what it saves. */
    private static final double LENGTH_EPS = 1e-4;

    /**
     * One number from settings.json. Read from the file, not RobotConfig, because RobotConfig leaves
     * out the bumper size and hides the gearing inside its motor model.
     */
    private static double setting(String key) throws Exception {
        Matcher m =
                Pattern.compile("\"" + key + "\"\\s*:\\s*(-?[0-9.]+(?:[eE][-+]?[0-9]+)?)")
                        .matcher(Files.readString(SETTINGS));
        assertTrue(m.find(), key + " is missing from " + SETTINGS);
        return Double.parseDouble(m.group(1));
    }

    private static void assertModuleAt(String prefix, double x, double y) throws Exception {
        String message = "Update " + prefix + "ModuleX/Y in " + SETTINGS + " when changing TunerConstants";
        assertEquals(x, setting(prefix + "ModuleX"), LENGTH_EPS, message);
        assertEquals(y, setting(prefix + "ModuleY"), LENGTH_EPS, message);
    }

    @Test
    void pathPlannerMassAndInertiaMatchDriveConstants() throws Exception {
        RobotConfig pathPlanner = RobotConfig.fromGUISettings();
        assertEquals(DriveConstants.ROBOT_MASS_KG, pathPlanner.massKG, 1e-9,
                "Update robotMass in pathplanner/settings.json when changing ROBOT_MASS_KG");
        assertEquals(DriveConstants.ROBOT_MOI, pathPlanner.MOI, 1e-9,
                "Update robotMOI in pathplanner/settings.json when changing ROBOT_MOI");
    }

    @Test
    void bumperSizeMatchesTheTagApproachFieldCheck() throws Exception {
        String message = " in " + SETTINGS + " and TeleopTuning must change together";
        assertEquals(
                TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS,
                setting("robotLength"),
                LENGTH_EPS,
                "robotLength" + message);
        assertEquals(
                TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS,
                setting("robotWidth"),
                LENGTH_EPS,
                "robotWidth" + message);
    }

    @Test
    void moduleGeometryMatchesTunerConstants() throws Exception {
        assertModuleAt("fl", TunerConstants.FrontLeft.LocationX, TunerConstants.FrontLeft.LocationY);
        assertModuleAt("fr", TunerConstants.FrontRight.LocationX, TunerConstants.FrontRight.LocationY);
        assertModuleAt("bl", TunerConstants.BackLeft.LocationX, TunerConstants.BackLeft.LocationY);
        assertModuleAt("br", TunerConstants.BackRight.LocationX, TunerConstants.BackRight.LocationY);
        assertEquals(
                TunerConstants.FrontLeft.LocationY - TunerConstants.FrontRight.LocationY,
                setting("robotTrackwidth"),
                LENGTH_EPS,
                "Update robotTrackwidth in " + SETTINGS + " when changing the module positions");
    }

    @Test
    void wheelAndGearingMatchTunerConstants() throws Exception {
        assertEquals(
                TunerConstants.FrontLeft.WheelRadius,
                setting("driveWheelRadius"),
                LENGTH_EPS,
                "Update driveWheelRadius in " + SETTINGS + " when changing kWheelRadius");
        assertEquals(
                TunerConstants.FrontLeft.DriveMotorGearRatio,
                setting("driveGearing"),
                1e-3,
                "Update driveGearing in " + SETTINGS + " when changing kDriveGearRatio");
        assertEquals(
                DriveConstants.WHEEL_COF,
                setting("wheelCOF"),
                1e-9,
                "Update wheelCOF in " + SETTINGS + " when changing WHEEL_COF");
    }

    @Test
    void driveMotorSpeedAndCurrentLimitMatchTheCode() throws Exception {
        ModuleConfig pathPlanner = RobotConfig.fromGUISettings().moduleConfig;
        assertEquals(
                TunerConstants.kSpeedAt12Volts.in(MetersPerSecond),
                pathPlanner.maxDriveVelocityMPS,
                1e-3,
                "Update maxDriveSpeed in " + SETTINGS + " when changing kSpeedAt12Volts");
        assertEquals(
                TunerConstants.FrontLeft.SlipCurrent,
                pathPlanner.driveCurrentLimit,
                1e-3,
                "Update driveCurrentLimit in " + SETTINGS + " when changing kSlipCurrent");

        // PathPlanner stores the motor after gearing. Apply the gearing from the same file, so a gearing
        // mismatch is reported only by the gearing test.
        DCMotor expected = DriveConstants.DRIVE_MOTOR.withReduction(setting("driveGearing"));
        String message = "Update driveMotorType in " + SETTINGS + " when changing DRIVE_MOTOR";
        assertEquals(expected.stallTorque, pathPlanner.driveMotor.stallTorque, 1e-6, message);
        assertEquals(expected.stallCurrent, pathPlanner.driveMotor.stallCurrent, 1e-6, message);
        assertEquals(expected.freeSpeed, pathPlanner.driveMotor.freeSpeed, 1e-6, message);
    }
}
