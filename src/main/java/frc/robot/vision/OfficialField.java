// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import java.io.IOException;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.security.MessageDigest;
import java.security.NoSuchAlgorithmException;
import java.util.Comparator;
import java.util.HashSet;
import java.util.HexFormat;
import java.util.List;
import java.util.Locale;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Quaternion;
import org.wpilib.math.geometry.Rotation3d;

/**
 * The season's official field: one built into WPILib, or its official layout file saved under
 * {@code src/main/deploy/apriltags/}, for a season newer than the WPILib version in use. Unlike a
 * practice map ({@link TagMap}), an official layout is trusted on a real field, so a file is checked
 * before it is used.
 *
 * <p>The comp bot has a copy. Both move to the lib later (MRT3216-Lib issue 160), so until then make a
 * fix in both robots.
 *
 * <p>The code can't know where the tags really are. {@link #fingerprint} only proves that the file on the
 * robot is the one that was converted and reviewed, not that WPILib's file was right.
 *
 * <p><b>Origin.</b> This robot's code, its PathPlanner paths and WPILib up to 2027 alpha 8 measure
 * from the right corner of the blue wall, with +X away from the blue drivers. From the 2027.1-1.0
 * beta, WPILib's files measure from the center of the field, with +X toward the blue drivers. The
 * file does not say which it uses, so {@link #originOf} works it out from where the tags are.
 * {@link #load} refuses a centered file; convert it once with {@code ./gradlew convertField}, and
 * give the converted file to the cameras too.
 *
 * @param field the official layout, or the built-in one when the file could not be used
 * @param name the layout's name, for the log
 * @param loadError why the file could not be used
 */
public record OfficialField(Field field, String name, Optional<String> loadError) {
    /** Official files start with this, so a practice map can never be loaded as an official one. */
    public static final String FILE_PREFIX = "official-";

    /** How far a file's field size may be from the expected one. Welded and AndyMark differ by 2 cm. */
    public static final double SIZE_TOLERANCE_METERS = 0.01;

    /** Tags can sit a little outside the field boundary. */
    private static final double OUTSIDE_FIELD_METERS = 0.5;

    /** No tag center is higher than this: catches inches entered as meters. */
    private static final double MAX_TAG_HEIGHT_METERS = 3.0;

    /** Where a layout's positions are measured from. */
    public enum Origin {
        /** The right corner of the blue alliance wall. What this robot's code uses. */
        BLUE_CORNER,
        /** The center of the field, +X toward the blue wall. WPILib 2027.1-1.0 beta and later. */
        FIELD_CENTER,
        /** The tags fit neither, or both. */
        UNKNOWN
    }

    /**
     * Picks the official layout for this run. If the file cannot be used, the built-in layout is
     * returned with a {@code loadError}, and {@link TagMap} then keeps vision off.
     *
     * @param file file name under {@code deploy/apriltags/}, or blank for the built-in field
     * @param deployDir the robot's deploy folder, only asked for when a file is set
     * @param builtIn the field built into WPILib
     * @param tagCount how many tags the file must have
     * @param lengthMeters the field length the file must have
     * @param widthMeters the field width the file must have
     * @param fingerprint the {@link #fingerprint} the file must have
     */
    public static OfficialField load(
            String file,
            Supplier<Path> deployDir,
            Fields builtIn,
            int tagCount,
            double lengthMeters,
            double widthMeters,
            String fingerprint) {
        Field builtInField = Field.loadField(builtIn);
        if (file == null || file.isBlank()) {
            return new OfficialField(builtInField, builtInField.getName(), Optional.empty());
        }
        Optional<String> error;
        try {
            if (!file.startsWith(FILE_PREFIX) || !TagMap.isPlainFileName(file)) {
                error =
                        Optional.of(
                                "the name must start with " + FILE_PREFIX + " and be a plain .json file name");
            } else {
                Field field = Field.loadFromFile(deployDir.get().resolve(TagMap.FOLDER).resolve(file));
                error =
                        problemWith(field, tagCount, lengthMeters, widthMeters)
                                .or(() -> fingerprintProblem(field, fingerprint));
                if (error.isEmpty()) {
                    return new OfficialField(field, file, Optional.empty());
                }
            }
        } catch (Exception e) {
            error = Optional.of("could not load it: " + e.getMessage());
        }
        return new OfficialField(
                builtInField, builtInField.getName(), error.map(reason -> file + ": " + reason));
    }

    /** Why this layout cannot be used as the official field, or empty when it can. */
    private static Optional<String> problemWith(
            Field field, int tagCount, double lengthMeters, double widthMeters) {
        List<FieldTag> tags = field.getTags();
        Set<Integer> ids = new HashSet<>();
        for (FieldTag tag : tags) {
            if (!ids.add(tag.getID())) {
                return Optional.of("tag " + tag.getID() + " is listed twice");
            }
            Pose3d pose = tag.getPose();
            Quaternion q = pose.getRotation().getQuaternion();
            for (double value :
                    new double[] {
                        pose.getX(), pose.getY(), pose.getZ(), q.getW(), q.getX(), q.getY(), q.getZ()
                    }) {
                if (!Double.isFinite(value)) {
                    return Optional.of("tag " + tag.getID() + " has a position or rotation that is not a number");
                }
            }
            if (pose.getZ() <= 0.0 || pose.getZ() > MAX_TAG_HEIGHT_METERS) {
                return Optional.of(
                        String.format(Locale.ROOT, "tag %d is at a height of %.3f m", tag.getID(), pose.getZ()));
            }
        }
        if (tags.size() != tagCount) {
            return Optional.of("it has " + tags.size() + " tags, expected " + tagCount);
        }
        // Written so that a NaN size fails too.
        if (!(Math.abs(field.getFieldLength() - lengthMeters) <= SIZE_TOLERANCE_METERS
                && Math.abs(field.getFieldWidth() - widthMeters) <= SIZE_TOLERANCE_METERS)) {
            return Optional.of(
                    String.format(
                            Locale.ROOT,
                            "its field is %.3f x %.3f m, expected %.3f x %.3f m",
                            field.getFieldLength(), field.getFieldWidth(), lengthMeters, widthMeters));
        }
        return switch (originOf(field)) {
            case BLUE_CORNER -> Optional.empty();
            case FIELD_CENTER ->
                    Optional.of(
                            "it is measured from the center of the field. Convert it with"
                                    + " ./gradlew convertField");
            case UNKNOWN -> Optional.of("its tags do not fit on the field");
        };
    }

    private static Optional<String> fingerprintProblem(Field field, String expected) {
        String actual = fingerprint(field);
        return actual.equals(expected)
                ? Optional.empty()
                : Optional.of(
                        "its fingerprint is "
                                + actual
                                + ", expected \""
                                + expected
                                + "\". Someone changed the file, or it is a different one");
    }

    /**
     * A short code for the field size and every tag's ID, position and rotation. Values are rounded to six
     * decimals (a micrometer for lengths), so a change of about that size or more, or two swapped IDs,
     * gives a different code. It is worked out from the values and not the file's bytes, because Git can
     * change a text file's line endings.
     */
    public static String fingerprint(Field field) {
        StringBuilder text = new StringBuilder();
        append(text, field.getFieldLength(), field.getFieldWidth());
        field.getTags().stream()
                .sorted(Comparator.comparingInt(FieldTag::getID))
                .forEach(
                        tag -> {
                            Pose3d pose = tag.getPose();
                            Quaternion q = pose.getRotation().getQuaternion();
                            text.append(tag.getID()).append(' ');
                            append(text, pose.getX(), pose.getY(), pose.getZ());
                            append(text, q.getW(), q.getX(), q.getY(), q.getZ());
                        });
        try {
            byte[] hash =
                    MessageDigest.getInstance("SHA-256")
                            .digest(text.toString().getBytes(StandardCharsets.UTF_8));
            return HexFormat.of().formatHex(hash, 0, 8);
        } catch (NoSuchAlgorithmException e) {
            throw new IllegalStateException(e); // Every Java has SHA-256.
        }
    }

    private static void append(StringBuilder text, double... values) {
        for (double value : values) {
            String rounded = String.format(Locale.ROOT, "%.6f", value);
            // Minus zero is the same place as zero, and a file does not keep the sign.
            text.append(rounded.equals("-0.000000") ? "0.000000" : rounded).append(' ');
        }
    }

    /** Works out where a layout is measured from, from which positions its tags cover. */
    public static Origin originOf(Field field) {
        double length = field.getFieldLength();
        double width = field.getFieldWidth();
        boolean fitsCorner = !field.getTags().isEmpty();
        boolean fitsCenter = fitsCorner;
        for (FieldTag tag : field.getTags()) {
            double x = tag.getPose().getX();
            double y = tag.getPose().getY();
            fitsCorner &= within(x, 0.0, length) && within(y, 0.0, width);
            fitsCenter &=
                    within(x, -length / 2.0, length / 2.0) && within(y, -width / 2.0, width / 2.0);
        }
        if (fitsCorner == fitsCenter) {
            return Origin.UNKNOWN;
        }
        return fitsCorner ? Origin.BLUE_CORNER : Origin.FIELD_CENTER;
    }

    private static boolean within(double value, double min, double max) {
        return value >= min - OUTSIDE_FIELD_METERS && value <= max + OUTSIDE_FIELD_METERS;
    }

    /**
     * The same field measured from the blue corner: a half turn about the field center, the reverse
     * of the change WPILib describes in {@code fields/README.md}.
     */
    public static Field toBlueCorner(Field centered) {
        if (originOf(centered) != Origin.FIELD_CENTER) {
            throw new IllegalArgumentException(
                    "not a field-center layout: its origin looks like " + originOf(centered));
        }
        double halfLength = centered.getFieldLength() / 2.0;
        double halfWidth = centered.getFieldWidth() / 2.0;
        Rotation3d halfTurn = new Rotation3d(0.0, 0.0, Math.PI);
        List<FieldTag> tags =
                centered.getTags().stream()
                        .map(
                                tag -> {
                                    Pose3d pose = tag.getPose();
                                    return new FieldTag(
                                            tag.getID(),
                                            new Pose3d(
                                                    halfLength - pose.getX(),
                                                    halfWidth - pose.getY(),
                                                    pose.getZ(),
                                                    pose.getRotation().rotateBy(halfTurn)));
                                })
                        .toList();
        // No field image: it is drawn for the centered layout, and nothing on the robot uses it.
        return new Field(
                centered.getName() + " (blue corner origin)",
                centered.season,
                centered.game,
                null,
                centered.getFieldLength(),
                centered.getFieldWidth(),
                centered.program,
                tags);
    }

    /**
     * Converts a layout file: {@code ./gradlew convertField -Pin=<WPILib file> -Pout=<new file>}.
     * Refuses a file that is not measured from the field center, or an output that already exists.
     */
    public static void main(String[] args) throws IOException {
        if (args.length != 2) {
            throw new IllegalArgumentException("Usage: <WPILib layout file> <new file>");
        }
        Path out = Path.of(args[1]);
        if (Files.exists(out)) {
            throw new IllegalArgumentException(out + " already exists");
        }
        Field converted = toBlueCorner(Field.loadFromFile(Path.of(args[0])));
        converted.serialize(out);
        // Read back, so the fingerprint is of what the robot will read.
        String fingerprint = fingerprint(Field.loadFromFile(out));
        System.out.printf(
                Locale.ROOT,
                "Wrote %s: %d tags, field %.3f x %.3f m, measured from the blue corner.%nFingerprint: %s%n",
                out,
                converted.getTags().size(),
                converted.getFieldLength(),
                converted.getFieldWidth(),
                fingerprint);
    }
}
