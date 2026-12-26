// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import java.nio.file.Path;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.regex.Pattern;
import org.mrt3216.lib.vision.VisionConsumer;
import org.wpilib.fields.Field;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

/**
 * The AprilTag map vision uses: the official field layout, or a practice map measured on our own
 * practice field and saved under {@code src/main/deploy/apriltags/}.
 *
 * <p>Safety rule: a practice map must never steer the robot on a real field. Once the robot is
 * connected to a field (FMS attached) while a practice map is loaded, {@link #gate} stops passing
 * vision poses to the drive until the code restarts, and {@code RobotContainer} raises a high
 * alert. Odometry keeps
 * working; only vision corrections stop. Vision cannot switch maps while running, because the map
 * is handed to vision once at start-up.
 *
 * @param field the layout vision and the X-button drive-to-tag use
 * @param name the map's name, logged under {@code Vision/TagMap/Name}
 * @param practice true when a practice map from the deploy folder is loaded
 * @param loadError why the practice map, or the official layout file, could not be loaded ({@code
 *     field} is then an official map to fall back on)
 */
public record TagMap(Field field, String name, boolean practice, Optional<String> loadError) {
    /** Deploy subfolder that holds practice maps. */
    public static final String FOLDER = "apriltags";

    /** A plain file name in {@link #FOLDER}: no folders, no "..", ends in .json. */
    private static final Pattern FILE_NAME = Pattern.compile("[A-Za-z0-9_-][A-Za-z0-9._-]*\\.json");

    /** True for a plain .json file name: no folders and no "..". */
    static boolean isPlainFileName(String name) {
        return FILE_NAME.matcher(name).matches() && !name.contains("..");
    }

    /**
     * Picks the map for this run. When the official layout file failed to load, nothing else is
     * tried: the error is kept, so vision stays off until it is fixed.
     *
     * @param practiceFile file name under {@code deploy/apriltags/}, or blank for the official map
     * @param deployDir the robot's deploy folder
     * @param official the official layout, used when no practice map is set or it fails to load
     */
    public static TagMap load(String practiceFile, Path deployDir, OfficialField official) {
        if (official.loadError().isPresent()) {
            return new TagMap(official.field(), official.name(), false, official.loadError());
        }
        return load(practiceFile, deployDir, official.field(), official.name());
    }

    /**
     * Picks the map for this run, with an official layout that is known to be good.
     *
     * @param practiceFile file name under {@code deploy/apriltags/}, or blank for the official map
     * @param deployDir the robot's deploy folder
     * @param official the official layout, used when no practice map is set or it fails to load
     * @param officialName name to log for the official layout
     */
    public static TagMap load(
            String practiceFile, Path deployDir, Field official, String officialName) {
        if (practiceFile == null || practiceFile.isBlank()) {
            return new TagMap(official, officialName, false, Optional.empty());
        }
        if (!isPlainFileName(practiceFile)) {
            return fallback(
                    official,
                    officialName,
                    "\"" + practiceFile + "\" is not a plain .json file name in deploy/" + FOLDER);
        }
        try {
            // Inside the try: a bad file name (InvalidPathException) also falls back.
            Path file = deployDir.resolve(FOLDER).resolve(practiceFile);
            Field field = Field.loadFromFile(file);
            if (!field.hasTags() || field.getTags().isEmpty()) {
                return fallback(official, officialName, practiceFile + " has no tags");
            }
            if (field.getFieldLength() <= 0.0 || field.getFieldWidth() <= 0.0) {
                return fallback(official, officialName, practiceFile + " has no field size");
            }
            if (OfficialField.originOf(field) == OfficialField.Origin.BLUE_CORNER) {
                return fallback(
                        official,
                        officialName,
                        practiceFile + " is measured from a corner; measure from the center of the area");
            }
            return new TagMap(field, practiceFile, true, Optional.empty());
        } catch (Exception e) {
            return fallback(
                    official, officialName, "could not load " + practiceFile + ": " + e.getMessage());
        }
    }

    private static TagMap fallback(Field official, String officialName, String reason) {
        return new TagMap(official, officialName, false, Optional.of(reason));
    }

    /**
     * True when a practice map was asked for, whether or not it loaded, or when the official layout
     * file failed to load. After a failed load the robot code falls back to an official map, but the
     * coprocessors may hold a different layout, so it is treated as practice all the same.
     */
    public boolean practiceConfigured() {
        return practice || loadError.isPresent();
    }

    /**
     * True when vision poses must not reach the drive (and drive-to-tag must not run): a practice
     * map on a real field, or a practice map or official file that failed to load, anywhere. A
     * failed load leaves the code on a fallback layout while the cameras may report positions from
     * another one, so neither can be trusted until the setting is fixed.
     */
    public boolean fusionBlocked(boolean fmsAttached) {
        return loadError.isPresent() || (practice && fmsAttached);
    }

    /**
     * Wraps the drive so vision poses are dropped while {@code blocked} is true. Heading and turn
     * rate still come from the drive, so vision's logging and checks keep running.
     */
    public static VisionConsumer gate(VisionConsumer drive, BooleanSupplier blocked) {
        return new VisionConsumer() {
            @Override
            public void addVisionMeasurement(
                    Pose2d visionRobotPose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
                if (!blocked.getAsBoolean()) {
                    drive.addVisionMeasurement(visionRobotPose, timestampSeconds, stdDevs);
                }
            }

            @Override
            public Rotation2d getRotation() {
                return drive.getRotation();
            }

            @Override
            public Optional<Rotation2d> headingAt(double timestampSeconds) {
                return drive.headingAt(timestampSeconds);
            }

            @Override
            public double yawRateRadPerSec() {
                return drive.yawRateRadPerSec();
            }

            @Override
            public double maxAbsYawRateBetween(double startSeconds, double endSeconds) {
                return drive.maxAbsYawRateBetween(startSeconds, endSeconds);
            }
        };
    }
}
