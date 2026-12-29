// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.Optional;
import org.junit.jupiter.api.Test;
import org.wpilib.driverstation.Alliance;

class StartHeadingTest {
    private static final Optional<Alliance> UNKNOWN = Optional.empty();
    private static final Optional<Alliance> BLUE = Optional.of(Alliance.BLUE);
    private static final Optional<Alliance> RED = Optional.of(Alliance.RED);

    private final StartHeading startHeading = new StartHeading();

    @Test
    void setsItOnceForRed() {
        assertFalse(startHeading.mustSet(false, UNKNOWN));
        assertTrue(startHeading.mustSet(false, RED));
        assertFalse(startHeading.mustSet(false, RED), "later turns by hand must count");
    }

    @Test
    void leavesTheStartingHeadingOnBlue() {
        assertFalse(startHeading.mustSet(false, UNKNOWN));
        assertFalse(startHeading.mustSet(false, BLUE));
    }

    @Test
    void setsItAgainWhenTheAllianceChanges() {
        assertFalse(startHeading.mustSet(false, BLUE));
        assertTrue(startHeading.mustSet(false, RED));
        assertTrue(startHeading.mustSet(false, BLUE));
    }

    @Test
    void aLostDriverStationIsNotAChange() {
        assertTrue(startHeading.mustSet(false, RED));
        assertFalse(startHeading.mustSet(false, UNKNOWN));
        assertFalse(startHeading.mustSet(false, RED));
    }

    @Test
    void theLoopThatFirstEnablesStillCounts() {
        assertFalse(startHeading.mustSet(false, UNKNOWN));
        assertTrue(startHeading.mustSet(true, RED));
        assertFalse(startHeading.mustSet(true, BLUE));
    }

    @Test
    void aResetByTheDriverWhileTheAllianceIsUnknownIsPutRight() {
        assertTrue(startHeading.mustSet(false, RED));
        startHeading.setByDriver(UNKNOWN);
        assertTrue(startHeading.mustSet(false, RED));
        startHeading.setByDriver(RED);
        assertFalse(startHeading.mustSet(false, RED));
    }

    @Test
    void neverAfterTheFirstEnable() {
        assertFalse(startHeading.mustSet(true, UNKNOWN));
        assertFalse(startHeading.mustSet(true, RED));
        assertFalse(startHeading.mustSet(false, RED));
        assertFalse(startHeading.mustSet(false, BLUE));
        assertFalse(startHeading.mustSet(false, RED));
    }
}
