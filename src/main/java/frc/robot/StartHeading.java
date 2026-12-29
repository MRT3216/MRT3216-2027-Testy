// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import java.util.Optional;
import org.wpilib.driverstation.Alliance;

/**
 * Says when to set the heading to "front faces away from our drivers" before a match, so teleop
 * drives the right way on red without an auto or the Menu button before it.
 *
 * <p>The robot starts at heading 0, which faces away from the blue drivers. On red that is 180
 * degrees off, and forward and back would be reversed. So the heading is set when the alliance turns
 * out to be red, and again if the alliance changes.
 *
 * <p>Only until the robot is first enabled. After that the heading is one the robot has driven with,
 * and a Driver Station that reconnects in a match can name the wrong alliance for a moment.
 */
final class StartHeading {
    /** The alliance whose drivers the heading was last set for. */
    private Alliance setFor = Alliance.BLUE;

    private boolean wasEnabled = false;

    /**
     * Call every loop.
     *
     * @param alliance empty while the Driver Station has not said it
     * @return true when the heading must be set now, for this alliance
     */
    boolean mustSet(boolean enabled, Optional<Alliance> alliance) {
        wasEnabled |= enabled;
        if (wasEnabled || alliance.isEmpty() || alliance.get() == setFor) {
            return false;
        }
        setFor = alliance.get();
        return true;
    }
}
