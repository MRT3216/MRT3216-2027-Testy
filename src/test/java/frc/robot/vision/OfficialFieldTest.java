// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.vision;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.constants.VisionConstants;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;
import java.util.stream.Collectors;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;
import org.wpilib.fields.Field;
import org.wpilib.fields.FieldTag;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Pose3d;
import org.wpilib.math.geometry.Rotation3d;

class OfficialFieldTest {
    private static final Path DEPLOY = Path.of("src/main/deploy");
    private static final Fields BUILT_IN = Fields.FRC_2026_REBUILT_WELDED;
    private static final Field WELDED = Field.loadField(BUILT_IN);
    private static final int TAGS = 32;
    private static final double LENGTH = 16.541;
    private static final double WIDTH = 8.069;

    private static final String PRACTICE_MAP = "practice-example.json";

    @TempDir Path deploy;

    @BeforeEach
    void copyThePracticeMap() throws IOException {
        Files.createDirectories(deploy.resolve(TagMap.FOLDER));
        Path file = Path.of(TagMap.FOLDER, PRACTICE_MAP);
        Files.copy(DEPLOY.resolve(file), deploy.resolve(file));
    }

    private static Field field(List<FieldTag> tags) {
        return new Field("Test", "2027", "Test", null, LENGTH, WIDTH, "frc", tags);
    }

    /** The built-in field the way WPILib stored it up to 2027 alpha 8: from the blue corner. */
    private static Field fromBlueCorner() {
        Rotation3d halfTurn = new Rotation3d(0, 0, Math.PI);
        return field(
                WELDED.getTags().stream()
                        .map(
                                tag ->
                                        new FieldTag(
                                                tag.getID(),
                                                new Pose3d(
                                                        LENGTH / 2 - tag.getPose().getX(),
                                                        WIDTH / 2 - tag.getPose().getY(),
                                                        tag.getPose().getZ(),
                                                        tag.getPose().getRotation().rotateBy(halfTurn))))
                        .toList());
    }

    private void save(String name, Field field) throws IOException {
        field.serialize(deploy.resolve(TagMap.FOLDER).resolve(name));
    }

    private OfficialField load(String name) {
        return load(name, OfficialField.fingerprint(WELDED));
    }

    private OfficialField load(String name, String fingerprint) {
        return OfficialField.load(name, () -> deploy, BUILT_IN, TAGS, LENGTH, WIDTH, fingerprint);
    }

    private void assertRefused(String name, String reason) {
        OfficialField official = load(name);
        String error = official.loadError().orElse("no error");
        assertTrue(error.contains(name) && error.contains(reason), error);
        assertEquals(WELDED, official.field(), "falls back to the built-in field");
        // Vision and drive-to-tag stay off, on and off the field, even with a good practice map.
        assertTrue(
                TagMap.load(PRACTICE_MAP, deploy, WELDED, "official").practice(),
                "test setup: the practice map next to the official file is good");
        for (String practice : List.of("", PRACTICE_MAP)) {
            TagMap map = TagMap.load(practice, deploy, official);
            assertTrue(map.fusionBlocked(false));
            assertTrue(map.fusionBlocked(true));
            assertEquals(official.loadError(), map.loadError());
        }
    }

    /** The field this code runs with: the check to rely on when switching to a new season. */
    @Test
    void theFieldInUseIsTheOneInTheManual() {
        assertEquals("", VisionConstants.OFFICIAL.loadError().orElse(""));
        Field field = VisionConstants.FIELD;
        assertEquals(VisionConstants.OFFICIAL_TAG_COUNT, field.getTags().size());
        double tolerance = OfficialField.SIZE_TOLERANCE_METERS;
        assertEquals(VisionConstants.OFFICIAL_LENGTH_METERS, field.getFieldLength(), tolerance);
        assertEquals(VisionConstants.OFFICIAL_WIDTH_METERS, field.getFieldWidth(), tolerance);
        assertEquals(OfficialField.Origin.FIELD_CENTER, OfficialField.originOf(field));
    }

    @Test
    void blankSettingUsesTheBuiltInField() {
        OfficialField official =
                OfficialField.load(
                        "",
                        () -> {
                            throw new AssertionError("no file, so no deploy folder needed");
                        },
                        BUILT_IN,
                        TAGS,
                        LENGTH,
                        WIDTH,
                        "");
        assertEquals(WELDED, official.field());
        assertEquals(WELDED.getName(), official.name());
        assertTrue(official.loadError().isEmpty());
    }

    @Test
    void officialFileIsTrustedOnARealField() throws IOException {
        // Tag 1 a little higher than in the built-in field, so the two can't be mixed up.
        List<FieldTag> tags = new ArrayList<>(WELDED.getTags());
        tags.replaceAll(tag -> tag.getID() == 1 ? new FieldTag(1, raised(tag.getPose())) : tag);
        Field expected = field(tags);
        save("official-test.json", expected);
        OfficialField official =
                load("official-test.json", OfficialField.fingerprint(expected));
        assertEquals("", official.loadError().orElse(""));
        assertEquals("official-test.json", official.name());
        assertEquals(tags, official.field().getTags());
        TagMap map = TagMap.load("", DEPLOY, official);
        assertEquals(official.field(), map.field(), "vision gets the layout from the file");
        assertEquals("official-test.json", map.name());
        assertFalse(map.practice());
        assertFalse(map.fusionBlocked(true));
        // A practice map still loads as one, and is still blocked on a real field.
        TagMap practice = TagMap.load("practice-example.json", DEPLOY, official);
        assertTrue(practice.practice());
        assertFalse(practice.fusionBlocked(false));
        assertTrue(practice.fusionBlocked(true));
    }

    private static Pose3d raised(Pose3d pose) {
        return new Pose3d(pose.getX(), pose.getY(), pose.getZ() + 0.1, pose.getRotation());
    }

    /** Two swapped IDs pass every other check, and would put the robot in the wrong place. */
    @Test
    void aFileThatIsNotTheReviewedOneIsRefused() throws IOException {
        List<FieldTag> swapped = new ArrayList<>(WELDED.getTags());
        swapped.replaceAll(
                tag ->
                        switch (tag.getID()) {
                            case 1 -> new FieldTag(2, tag.getPose());
                            case 2 -> new FieldTag(1, tag.getPose());
                            default -> tag;
                        });
        save("official-swapped.json", field(swapped));
        assertRefused("official-swapped.json", "its fingerprint is");

        List<FieldTag> moved = new ArrayList<>(WELDED.getTags());
        moved.replaceAll(tag -> tag.getID() == 1 ? new FieldTag(1, raised(tag.getPose())) : tag);
        save("official-moved.json", field(moved));
        assertRefused("official-moved.json", "its fingerprint is");

        // Forgetting to set the fingerprint also keeps vision off.
        save("official-unset.json", WELDED);
        String error = load("official-unset.json", "").loadError().orElse("no error");
        assertTrue(error.contains(OfficialField.fingerprint(WELDED)), error);
    }

    @Test
    void theFingerprintIgnoresTagOrder() {
        List<FieldTag> reversed = new ArrayList<>(WELDED.getTags());
        Collections.reverse(reversed);
        assertEquals(OfficialField.fingerprint(WELDED), OfficialField.fingerprint(field(reversed)));
    }

    /** A file does not keep the sign of a zero, so it must not count. */
    @Test
    void theFingerprintIgnoresTheSignOfZero() {
        Field plus = field(List.of(new FieldTag(1, new Pose3d(0.0, 1, 1, Rotation3d.ZERO))));
        Field minus = field(List.of(new FieldTag(1, new Pose3d(-0.0, 1, 1, Rotation3d.ZERO))));
        assertEquals(OfficialField.fingerprint(plus), OfficialField.fingerprint(minus));
    }

    @Test
    void theFingerprintCoversTheFieldSizeAndEveryPartOfATag() {
        List<Field> fields =
                List.of(
                        oneTag(LENGTH, WIDTH, 1, 1, 2, 1, 0),
                        oneTag(LENGTH + 0.001, WIDTH, 1, 1, 2, 1, 0),
                        oneTag(LENGTH, WIDTH + 0.001, 1, 1, 2, 1, 0),
                        oneTag(LENGTH, WIDTH, 2, 1, 2, 1, 0),
                        oneTag(LENGTH, WIDTH, 1, 1.001, 2, 1, 0),
                        oneTag(LENGTH, WIDTH, 1, 1, 2.001, 1, 0),
                        oneTag(LENGTH, WIDTH, 1, 1, 2, 1.001, 0),
                        oneTag(LENGTH, WIDTH, 1, 1, 2, 1, 0.01));
        long different = fields.stream().map(OfficialField::fingerprint).distinct().count();
        assertEquals(fields.size(), different);
    }

    private static Field oneTag(
            double length, double width, int id, double x, double y, double z, double yaw) {
        Pose3d pose = new Pose3d(x, y, z, new Rotation3d(0, 0, yaw));
        return new Field(
                "Test", "2027", "Test", null, length, width, "frc", List.of(new FieldTag(id, pose)));
    }

    /** Some computers write 1,5 for 1.5. The fingerprint and the messages must not change. */
    @Test
    void aDecimalCommaComputerGivesTheSameResults() throws IOException {
        String expected = OfficialField.fingerprint(WELDED);
        Locale before = Locale.getDefault();
        try {
            Locale.setDefault(Locale.GERMANY);
            assertEquals(expected, OfficialField.fingerprint(WELDED));
            save("official-andymark.json", Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK));
            assertRefused("official-andymark.json", "expected 16.541 x 8.069 m");
            saveWithTag1("official-low.json", "-0.889", quaternionJson(0, 0, 0, 1));
            assertRefused("official-low.json", "tag 1 is at a height of -0.889 m");
        } finally {
            Locale.setDefault(before);
        }
    }

    @Test
    void wrongFilesAreRefused() throws IOException {
        List<FieldTag> tags = WELDED.getTags();
        save("official-few.json", field(tags.subList(0, 31)));
        assertRefused("official-few.json", "31 tags, expected 32");

        List<FieldTag> twice = new ArrayList<>(tags.subList(0, 31));
        twice.add(tags.get(0));
        save("official-twice.json", field(twice));
        assertRefused("official-twice.json", "listed twice");

        // The AndyMark field is 2 cm shorter than the welded one.
        save("official-andymark.json", Field.loadField(Fields.FRC_2026_REBUILT_ANDY_MARK));
        assertRefused("official-andymark.json", "expected 16.541 x 8.069 m");

        save("official-corner.json", fromBlueCorner());
        assertRefused("official-corner.json", "measured from the corner");

        Files.writeString(deploy.resolve(TagMap.FOLDER).resolve("official-broken.json"), "{ not json");
        assertRefused("official-broken.json", "could not load it");
        assertRefused("official-missing.json", "could not load it");
    }

    /** The built-in field with tag 1 moved to a new height and rotation, written as JSON text. */
    private void saveWithTag1(String name, String z, String quaternion) throws IOException {
        Pose3d pose = WELDED.getTagPose(1).orElseThrow();
        String rest =
                WELDED.getTags().stream()
                        .filter(tag -> tag.getID() != 1)
                        .map(
                                tag -> {
                                    var q = tag.getPose().getRotation().getQuaternion();
                                    return tagJson(
                                            tag.getID(),
                                            tag.getPose(),
                                            "" + tag.getPose().getZ(),
                                            quaternionJson(q.getW(), q.getX(), q.getY(), q.getZ()));
                                })
                        .collect(Collectors.joining(","));
        Files.writeString(
                deploy.resolve(TagMap.FOLDER).resolve(name),
                "{\"name\":\"Test\",\"season\":\"2027\",\"game\":\"Test\",\"program\":\"frc\","
                        + "\"field-dimensions\":{\"length\":16.541,\"width\":8.069},\"field-tags\":["
                        + tagJson(1, pose, z, quaternion)
                        + ","
                        + rest
                        + "]}");
    }

    private static String quaternionJson(double w, double x, double y, double z) {
        return "{\"W\":" + w + ",\"X\":" + x + ",\"Y\":" + y + ",\"Z\":" + z + "}";
    }

    private static String tagJson(int id, Pose3d pose, String z, String quaternion) {
        return "{\"ID\":" + id + ",\"pose\":{\"translation\":{\"x\":" + pose.getX() + ",\"y\":"
                + pose.getY() + ",\"z\":" + z + "},\"rotation\":{\"quaternion\":" + quaternion + "}}}";
    }

    @Test
    void impossibleTagPosesAreRefused() throws IOException {
        String facingBlue = quaternionJson(1, 0, 0, 0);
        saveWithTag1("official-good.json", "0.889", facingBlue);
        assertEquals("", load("official-good.json").loadError().orElse(""), "test setup");

        saveWithTag1("official-low.json", "-0.889", facingBlue);
        assertRefused("official-low.json", "tag 1 is at a height of -0.889 m");
        saveWithTag1("official-inches.json", "35.0", facingBlue);
        assertRefused("official-inches.json", "tag 1 is at a height of 35.000 m");
        // A number too big for a double reads as infinity.
        saveWithTag1("official-infinite.json", "1e999", facingBlue);
        assertRefused("official-infinite.json", "tag 1 has a position or rotation that is not a number");
        saveWithTag1("official-bad-rotation.json", "0.889", "{\"W\":1e999,\"X\":0,\"Y\":0,\"Z\":1}");
        assertRefused("official-bad-rotation.json", "tag 1 has a position or rotation that is not a number");
    }

    @Test
    void onlyAnOfficialFileNameIsAccepted() throws IOException {
        save("shop.json", WELDED); // a practice map of a full field would pass every other check
        for (String name :
                List.of("shop.json", "practice-shop.json", "../official-x.json", "official-/../x.json")) {
            assertRefused(name, "must start with official-");
        }
    }

    @Test
    void findsTheOrigin() {
        for (Fields builtIn : List.of(BUILT_IN, Fields.FRC_2026_REBUILT_ANDY_MARK)) {
            assertEquals(
                    OfficialField.Origin.FIELD_CENTER, OfficialField.originOf(Field.loadField(builtIn)));
        }
        assertEquals(OfficialField.Origin.BLUE_CORNER, OfficialField.originOf(fromBlueCorner()));
        assertEquals(OfficialField.Origin.UNKNOWN, OfficialField.originOf(field(List.of())));
        // One tag near the middle of the field fits both.
        assertEquals(
                OfficialField.Origin.UNKNOWN,
                OfficialField.originOf(
                        field(List.of(new FieldTag(1, new Pose3d(3, 2, 1, Rotation3d.ZERO))))));
    }
}
