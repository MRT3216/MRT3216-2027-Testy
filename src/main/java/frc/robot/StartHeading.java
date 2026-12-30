// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;

/**
 * Says when to correct the heading for our alliance, so teleop drives the right way on red without an
 * auto or the Menu button before it.
 *
 * <p>The robot starts at heading 0, which faces away from the blue drivers. On red that is 180
 * degrees off, and forward and back would be reversed. So until the robot is first enabled, the
 * heading is set to "front faces away from our drivers" when the alliance turns out to be red, and
 * again if the alliance changes.
 *
 * <p>Once the robot has been enabled and the alliance is known, the heading is left alone: a Driver
 * Station that reconnects in a match can name the wrong alliance for a moment.
 *
 * <p>If the robot is enabled before the alliance is known, the heading was a guess for blue. When red
 * arrives, the heading of that moment is turned 180 degrees, because the robot may have turned since.
 * Field-relative drive flips for red at the same time, so the robot keeps going the same way.
 *
 * <p>A heading that a camera confirmed is left alone in both cases: the robot really stands that way.
 *
 * <p>An auto that starts before the alliance is known sets its start for blue, so its heading is the
 * same guess. The caller does not ask while an auto runs, so the turn comes when the auto has ended.
 */
final class StartHeading {
    /** What to do with the heading now. */
    enum Change {
        NONE,
        /** Set it to "front faces away from our drivers". */
        FACE_AWAY,
        /** Turn the current heading 180 degrees. */
        TURN_AROUND
    }

    /** The alliance whose drivers the heading was last set for; blue is a guess until it is known. */
    private Alliance setFor = Alliance.BLUE;

    private boolean known = false;
    private boolean wasEnabled = false;

    /**
     * Call before an auto starts, and every loop except while an auto runs, before anything drives: in
     * the first enabled loop the heading can still change.
     *
     * @param enabled read this before the alliance, so an enable is never paired with an older alliance
     * @param alliance empty while the Driver Station has not said it
     * @param trusted a camera has confirmed the heading
     */
    Change update(boolean enabled, Optional<Alliance> alliance, boolean trusted) {
        boolean locked = wasEnabled && known;
        wasEnabled |= enabled;
        if (locked || alliance.isEmpty()) {
            return Change.NONE;
        }
        known = true;
        if (alliance.get() == setFor) {
            return Change.NONE;
        }
        setFor = alliance.get();
        if (trusted) {
            return Change.NONE; // measured, so better than any guess
        }
        return wasEnabled ? Change.TURN_AROUND : Change.FACE_AWAY;
    }

    /**
     * Call when the driver resets the heading (Menu), so a reset made while the alliance is unknown is
     * put right when the alliance is known.
     *
     * @param alliance the alliance the heading was reset for; empty counts as blue, as in Lib
     */
    void setByDriver(Optional<Alliance> alliance) {
        setFor = alliance.orElse(Alliance.BLUE);
        known = alliance.isPresent();
    }
}
