// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static frc.robot.StartHeading.Change.FACE_AWAY;
import static frc.robot.StartHeading.Change.NONE;
import static frc.robot.StartHeading.Change.TURN_AROUND;
import static org.junit.jupiter.api.Assertions.assertEquals;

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
        assertEquals(NONE, startHeading.update(false, UNKNOWN, false));
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        assertEquals(NONE, startHeading.update(false, RED, false), "later turns by hand must count");
    }

    @Test
    void leavesTheStartingHeadingOnBlue() {
        assertEquals(NONE, startHeading.update(false, UNKNOWN, false));
        assertEquals(NONE, startHeading.update(false, BLUE, false));
    }

    @Test
    void setsItAgainWhenTheAllianceChanges() {
        assertEquals(NONE, startHeading.update(false, BLUE, false));
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        assertEquals(FACE_AWAY, startHeading.update(false, BLUE, false));
    }

    @Test
    void aLostDriverStationIsNotAChange() {
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        assertEquals(NONE, startHeading.update(false, UNKNOWN, false));
        assertEquals(NONE, startHeading.update(false, RED, false));
    }

    @Test
    void theLoopThatFirstEnablesStillCounts() {
        assertEquals(NONE, startHeading.update(false, UNKNOWN, false));
        assertEquals(TURN_AROUND, startHeading.update(true, RED, false));
        assertEquals(NONE, startHeading.update(true, BLUE, false));
    }

    @Test
    void aResetByTheDriverWhileTheAllianceIsUnknownIsPutRight() {
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        startHeading.setByDriver(UNKNOWN);
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        startHeading.setByDriver(RED);
        assertEquals(NONE, startHeading.update(false, RED, false));
    }

    @Test
    void neverAfterAnEnableWithTheAllianceKnown() {
        assertEquals(NONE, startHeading.update(false, BLUE, false));
        assertEquals(NONE, startHeading.update(true, UNKNOWN, false));
        assertEquals(NONE, startHeading.update(true, RED, false));
        assertEquals(NONE, startHeading.update(false, RED, false));
    }

    @Test
    void redThatArrivesAfterTheEnableTurnsTheHeadingOnce() {
        assertEquals(NONE, startHeading.update(true, UNKNOWN, false));
        assertEquals(NONE, startHeading.update(false, UNKNOWN, false));
        assertEquals(TURN_AROUND, startHeading.update(false, RED, false), "also when disabled again");
        assertEquals(NONE, startHeading.update(true, BLUE, false));
        assertEquals(NONE, startHeading.update(true, RED, false));
    }

    @Test
    void aTrustedHeadingIsNotTurned() {
        assertEquals(NONE, startHeading.update(true, UNKNOWN, true));
        assertEquals(NONE, startHeading.update(true, RED, true));
        assertEquals(NONE, startHeading.update(true, RED, false), "decided once");
    }

    @Test
    void aTrustedHeadingIsNotReplacedBeforeTheFirstEnable() {
        assertEquals(NONE, startHeading.update(false, UNKNOWN, true));
        assertEquals(NONE, startHeading.update(false, RED, true));
        assertEquals(NONE, startHeading.update(true, RED, false), "decided once");
    }

    @Test
    void aResetByTheDriverWhileEnabledAndUnknownIsPutRight() {
        assertEquals(FACE_AWAY, startHeading.update(false, RED, false));
        assertEquals(NONE, startHeading.update(true, UNKNOWN, false));
        startHeading.setByDriver(UNKNOWN);
        assertEquals(TURN_AROUND, startHeading.update(true, RED, false));
    }
}
