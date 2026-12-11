// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.VisionParams;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Rotation3d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.geometry.Translation3d;
import org.wpilib.math.util.Units;

/**
 * Testy's cameras. Testy runs two or four PhotonVision cameras, plus an optional Limelight so the
 * two systems can be compared on the same robot. Each camera logs its accepted and rejected poses
 * separately under {@code Vision/Camera<N>} in AdvantageScope.
 */
public final class VisionConstants {
    private VisionConstants() {}

    /**
     * AprilTag layout: welded or AndyMark, whichever the event uses. Change to the 2027 field once
     * WPILib publishes it.
     */
    public static final Fields FIELD_TYPE = Fields.FRC_2026_REBUILT_WELDED;

    /** The official layout for {@link #FIELD_TYPE}. */
    public static final Field FIELD = Field.loadField(FIELD_TYPE);

    /**
     * Practice-field tag map: a file name under {@code src/main/deploy/apriltags/}, for example
     * {@code "practice-shop.json"}, or blank for the official layout. Keep this blank on main; set it
     * only on a practice branch. If the robot connects to a real field (FMS attached) while a
     * practice map is loaded, vision stops correcting the pose and a high alert says why. See the
     * README there for how to measure and write a practice map.
     */
    public static final String PRACTICE_TAG_MAP = "";

    /**
     * Tags that may be used for pose this game. Empty allows every tag on the field; for 2027, list
     * only the tags that are fixed to the field.
     */
    public static final Set<Integer> ALLOWED_TAGS = Set.of();

    /**
     * Trust values and limits. Defaults until measured with the tuning procedure; every value is
     * also a tunable number under /Tuning/Vision.
     */
    public static final VisionParams PARAMS = VisionParams.defaults();

    /**
     * PhotonVision cameras. The name must match the camera name in the PhotonVision UI.
     *
     * <p>CONFIRM: names and mounts. The first camera uses the 2025 "Center_Cam" mount as a starting
     * point; the second is a placeholder. To add a third or fourth camera, add a line here.
     *
     * <p>Mount: x forward, y left, z up from the robot center on the floor; pitch is positive
     * when the camera tilts down.
     */
    public static final List<CameraConfig> PHOTON_CAMERAS =
            List.of(
                    new CameraConfig(
                            "Center_Cam",
                            new Transform3d(
                                    new Translation3d(
                                            Units.inchesToMeters(-0.3225),
                                            Units.inchesToMeters(4.4432),
                                            Units.inchesToMeters(12.6533)),
                                    new Rotation3d(0.0, Units.degreesToRadians(5.0), Units.degreesToRadians(-5.0)))),
                    new CameraConfig(
                            "Back_Cam",
                            new Transform3d(
                                    new Translation3d(
                                            Units.inchesToMeters(-10.0), 0.0, Units.inchesToMeters(12.0)),
                                    new Rotation3d(0.0, Units.degreesToRadians(-15.0), Math.PI))));

    /** Set true when the Limelight is mounted, to log it next to the PhotonVision cameras. */
    public static final boolean LIMELIGHT_ENABLED = false;

    /**
     * The Limelight. The code pushes this mount to it on boot, so set it here, not in the Limelight
     * UI. It starts log-only: its poses go through the same rules and are logged as accepted or
     * rejected, but never move the robot pose, so it can be judged against PhotonVision fairly.
     * Turn fusion on (withLogOnly(false)) only if it wins the comparison.
     *
     * <p>CONFIRM: mount. Placeholder: next to Center_Cam.
     */
    public static final CameraConfig LIMELIGHT =
            new CameraConfig(
                            "limelight",
                            new Transform3d(
                                    new Translation3d(
                                            Units.inchesToMeters(-0.3225),
                                            Units.inchesToMeters(-4.0),
                                            Units.inchesToMeters(12.6533)),
                                    new Rotation3d(0.0, Units.degreesToRadians(5.0), 0.0)))
                    .withLogOnly(true);

    /** Every camera in the order the vision subsystem uses: PhotonVision first, then Limelight. */
    public static List<CameraConfig> allCameras() {
        List<CameraConfig> cameras = new ArrayList<>(PHOTON_CAMERAS);
        if (LIMELIGHT_ENABLED) {
            cameras.add(LIMELIGHT);
        }
        return cameras;
    }
}
