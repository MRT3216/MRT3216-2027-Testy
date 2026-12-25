// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.DriveConstants;
import frc.robot.constants.TeleopTuning;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.util.ControllerUtil;

class TeleopTuningTest {
    private static final double DEADBAND = DriveConstants.TELEOP.deadband();
    private static final double EPS = 1e-12;

    private static double cappedRotation(double stick) {
        return ControllerUtil.shapeRotation(TeleopTuning.scaleTurnStick(stick, DEADBAND), DEADBAND);
    }

    @Test
    void turnRateFractionIsAboveZeroAndAtMostOne() {
        assertTrue(
                TeleopTuning.TURN_RATE_FRACTION > 0.0 && TeleopTuning.TURN_RATE_FRACTION <= 1.0,
                "TURN_RATE_FRACTION in TeleopTuning.java must be above 0 and at most 1, but is "
                        + TeleopTuning.TURN_RATE_FRACTION);
    }

    @Test
    void fullStickRequestsTheChosenFractionOfTheNormalTurnRateInEitherDirection() {
        assertEquals(TeleopTuning.TURN_RATE_FRACTION, cappedRotation(1.0), EPS);
        assertEquals(-TeleopTuning.TURN_RATE_FRACTION, cappedRotation(-1.0), EPS);
    }

    @Test
    void preservesTheDeadbandAndScalesTheExistingResponseCurve() {
        for (double stick : new double[] {-DEADBAND, 0.0, DEADBAND}) {
            assertEquals(0.0, cappedRotation(stick), EPS);
        }
        for (double stick : new double[] {-0.6, -DEADBAND - 0.01, DEADBAND + 0.01, 0.6}) {
            assertEquals(
                    TeleopTuning.TURN_RATE_FRACTION * ControllerUtil.shapeRotation(stick, DEADBAND),
                    cappedRotation(stick),
                    EPS);
        }
    }

    /**
     * The tag approach config is built from positional numbers, so a swapped argument would compile.
     * Compare each component by name: only the two translation profile limits may differ from Lib's
     * defaults.
     */
    @Test
    void tagApproachConfigChangesOnlyTheTranslationLimits() {
        DriveToPose.Config c = TeleopTuning.tagApproachConfig();
        DriveToPose.Config d = DriveToPose.Config.defaults();

        assertEquals(1.0, c.driveMaxVelocity(), EPS);
        assertEquals(1.5, c.driveMaxAcceleration(), EPS);
        assertEquals(TeleopTuning.TAG_APPROACH_MAX_VELOCITY, c.driveMaxVelocity(), EPS);
        assertEquals(TeleopTuning.TAG_APPROACH_MAX_ACCELERATION, c.driveMaxAcceleration(), EPS);

        assertEquals(d.driveKp(), c.driveKp(), EPS);
        assertEquals(d.driveKd(), c.driveKd(), EPS);
        assertEquals(d.thetaKp(), c.thetaKp(), EPS);
        assertEquals(d.thetaKd(), c.thetaKd(), EPS);
        assertEquals(d.thetaMaxVelocity(), c.thetaMaxVelocity(), EPS);
        assertEquals(d.thetaMaxAcceleration(), c.thetaMaxAcceleration(), EPS);
        assertEquals(d.positionToleranceMeters(), c.positionToleranceMeters(), EPS);
        assertEquals(d.angleToleranceRad(), c.angleToleranceRad(), EPS);
        assertEquals(d.ffMinRadiusMeters(), c.ffMinRadiusMeters(), EPS);
        assertEquals(d.ffMaxRadiusMeters(), c.ffMaxRadiusMeters(), EPS);
        assertEquals(d.thetaFfMinErrorRad(), c.thetaFfMinErrorRad(), EPS);
        assertEquals(d.thetaFfMaxErrorRad(), c.thetaFfMaxErrorRad(), EPS);
        assertEquals(d.retargetThresholdMeters(), c.retargetThresholdMeters(), EPS);
        assertEquals(d.finishSpeedToleranceMps(), c.finishSpeedToleranceMps(), EPS);
        assertEquals(d.finishOmegaToleranceRadPerSec(), c.finishOmegaToleranceRadPerSec(), EPS);
    }
}
