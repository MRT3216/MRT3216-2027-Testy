// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.constants;

import frc.robot.vision.OfficialField;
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
import org.wpilib.math.util.UnitConversions;
import org.wpilib.system.Filesystem;

/**
 * Testy's cameras. Testy runs two or four PhotonVision cameras, plus an optional Limelight so the
 * two systems can be compared on the same robot. Each camera logs its accepted and rejected poses
 * separately under {@code Vision/Camera<N>} in AdvantageScope.
 */
public final class VisionConstants {
    private VisionConstants() {}

    /**
     * The official field built into WPILib: welded or AndyMark, whichever the event uses. Our WPILib
     * version ends at 2026; load a newer field with {@link #OFFICIAL_LAYOUT_FILE}.
     */
    public static final Fields FIELD_TYPE = Fields.FRC_2026_REBUILT_WELDED;

    /**
     * Official layout file, for a field our WPILib version does not have: a file name under {@code
     * src/main/deploy/apriltags/}, for example {@code "official-2027-welded.json"}, or blank for
     * {@link #FIELD_TYPE}. Use WPILib's file as it is; the README in that folder has the steps. If the
     * file is missing or wrong, vision stays off and a high alert says why.
     */
    public static final String OFFICIAL_LAYOUT_FILE = "";

    /**
     * How many tags the official field has, and its size in meters. Type these from the game manual
     * or field drawings, not from the layout file: they are there to catch a wrong file.
     */
    public static final int OFFICIAL_TAG_COUNT = 32;

    public static final double OFFICIAL_LENGTH_METERS = 16.541;
    public static final double OFFICIAL_WIDTH_METERS = 8.069;

    /**
     * The code of {@link #OFFICIAL_LAYOUT_FILE}, as the build shows it while this is wrong. If the file
     * is edited or swapped later, it no longer matches and the file is refused. Blank when no file is set.
     */
    public static final String OFFICIAL_LAYOUT_FINGERPRINT = "";

    /** The official layout: {@link #OFFICIAL_LAYOUT_FILE} if set, else {@link #FIELD_TYPE}. */
    public static final OfficialField OFFICIAL =
            OfficialField.load(
                    OFFICIAL_LAYOUT_FILE,
                    () -> Filesystem.getDeployDirectory().toPath(),
                    FIELD_TYPE,
                    OFFICIAL_TAG_COUNT,
                    OFFICIAL_LENGTH_METERS,
                    OFFICIAL_WIDTH_METERS,
                    OFFICIAL_LAYOUT_FINGERPRINT);

    /** The official field, measured from its center, with +X toward the blue wall. */
    public static final Field FIELD = OFFICIAL.field();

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
                                            UnitConversions.inchesToMeters(-0.3225),
                                            UnitConversions.inchesToMeters(4.4432),
                                            UnitConversions.inchesToMeters(12.6533)),
                                    new Rotation3d(0.0, UnitConversions.degreesToRadians(5.0), UnitConversions.degreesToRadians(-5.0)))),
                    new CameraConfig(
                            "Back_Cam",
                            new Transform3d(
                                    new Translation3d(
                                            UnitConversions.inchesToMeters(-10.0), 0.0, UnitConversions.inchesToMeters(12.0)),
                                    new Rotation3d(0.0, UnitConversions.degreesToRadians(-15.0), Math.PI))));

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
                                            UnitConversions.inchesToMeters(-0.3225),
                                            UnitConversions.inchesToMeters(-4.0),
                                            UnitConversions.inchesToMeters(12.6533)),
                                    new Rotation3d(0.0, UnitConversions.degreesToRadians(5.0), 0.0)))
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
