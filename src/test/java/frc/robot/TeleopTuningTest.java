// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;

import frc.robot.constants.DriveConstants;
import frc.robot.constants.TeleopTuning;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.util.ControllerUtil;

class TeleopTuningTest {
    private static final double DEADBAND = DriveConstants.TELEOP.deadband();
    private static final double EPS = 1e-12;

    private static double cappedRotation(double stick) {
        return ControllerUtil.shapeRotation(TeleopTuning.scaleTurnStick(stick, DEADBAND), DEADBAND);
    }

    @Test
    void fullStickRequestsHalfTheNormalTurnRateInEitherDirection() {
        assertEquals(0.5, cappedRotation(1.0), EPS);
        assertEquals(-0.5, cappedRotation(-1.0), EPS);
    }

    @Test
    void preservesTheDeadbandAndScalesTheExistingResponseCurve() {
        for (double stick : new double[] {-DEADBAND, 0.0, DEADBAND}) {
            assertEquals(0.0, cappedRotation(stick), EPS);
        }
        for (double stick : new double[] {-0.6, -DEADBAND - 0.01, DEADBAND + 0.01, 0.6}) {
            assertEquals(0.5 * ControllerUtil.shapeRotation(stick, DEADBAND), cappedRotation(stick), EPS);
        }
    }
}
