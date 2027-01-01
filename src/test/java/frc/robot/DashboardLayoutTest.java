// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.DashboardLayout.Tile;
import frc.robot.constants.TeleopTuning;
import frc.robot.constants.VisionConstants;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;
import java.util.TreeSet;
import java.util.stream.Collectors;
import org.junit.jupiter.api.Test;

/**
 * Checks the Elastic layout file on its own. {@link RobotSimTest} checks that the robot really
 * publishes what each tile shows.
 */
class DashboardLayoutTest {
    /** The area that fits a 1920x1080 screen with the Driver Station docked under Elastic. */
    private static final double MAX_WIDTH = 1536;

    private static final double MAX_HEIGHT = 640;

    private static final String OUTPUTS = "/AdvantageKit/RealOutputs/";

    @Test
    void hasTheFourTabs() throws IOException {
        assertEquals(
                List.of("Before match", "Drive", "Pit check", "Testing"),
                DashboardLayout.tiles().stream().map(Tile::tab).distinct().toList());
    }

    @Test
    void tilesFitTheScreenAndDoNotOverlap() throws IOException {
        List<Tile> tiles = DashboardLayout.tiles();
        for (int i = 0; i < tiles.size(); i++) {
            Tile tile = tiles.get(i);
            String name = tile.tab() + " / " + tile.title();
            assertTrue(tile.width() > 0 && tile.height() > 0, name + " has no size");
            assertTrue(tile.x() >= 0 && tile.x() + tile.width() <= MAX_WIDTH, name + " is too wide");
            assertTrue(tile.y() >= 0 && tile.y() + tile.height() <= MAX_HEIGHT, name + " is too tall");
            for (Tile other : tiles.subList(i + 1, tiles.size())) {
                assertFalse(tile.overlaps(other), name + " overlaps " + other.title());
            }
        }
    }

    /** A camera added, renamed or moved in VisionConstants must be changed on the dashboard too. */
    @Test
    void cameraTilesMatchTheCamerasInTheCode() throws IOException {
        List<String> expected = new ArrayList<>();
        for (int i = 0; i < VisionConstants.allCameras().size(); i++) {
            expected.add(
                    VisionConstants.allCameras().get(i).name()
                            + " = /AdvantageKit/Vision/Camera"
                            + i
                            + "/Connected");
        }
        for (String tab : List.of("Before match", "Drive", "Testing")) {
            assertEquals(
                    expected,
                    DashboardLayout.tiles().stream()
                            .filter(tile -> tile.tab().equals(tab))
                            .filter(tile -> tile.topic().matches("/AdvantageKit/Vision/Camera\\d+/Connected"))
                            .map(tile -> tile.title() + " = " + tile.topic())
                            .toList(),
                    tab);
        }
    }

    /** The Testing tab shows each camera's refused poses and its mount check, by index and by name. */
    @Test
    void testingTabCoversEveryCamera() throws IOException {
        Set<String> expected = new TreeSet<>();
        for (int i = 0; i < VisionConstants.allCameras().size(); i++) {
            String mountCheck =
                    OUTPUTS + "Vision/TransformCheck/" + VisionConstants.allCameras().get(i).name();
            expected.add(OUTPUTS + "Vision/Camera" + i + "/RejectReasons");
            expected.add(mountCheck + "/TranslationErrorCm");
            expected.add(mountCheck + "/RotationErrorDeg");
        }
        assertEquals(
                expected,
                DashboardLayout.tiles().stream()
                        .filter(tile -> tile.tab().equals("Testing"))
                        .map(Tile::topic)
                        .filter(topic -> topic.matches(OUTPUTS + "Vision/(TransformCheck/.*|Camera\\d+/.*)"))
                        .collect(Collectors.toCollection(TreeSet::new)));
    }

    @Test
    void uncheckedTopicsAreAllStillOnTheDashboard() throws IOException {
        Set<String> unused = new TreeSet<>(DashboardLayout.NOT_IN_THE_SIM_TEST);
        DashboardLayout.tiles().forEach(tile -> unused.remove(tile.topic()));
        assertEquals(Set.of(), unused, "take these off NOT_IN_THE_SIM_TEST");
    }

    /** A topic on the list must come off it once the sim publishes it, table or not. */
    @Test
    void aPublishedTopicOnTheUncheckedListIsReported() {
        Tile table = tile("Alerts", "/Table", null);
        Tile value = tile("Text Display", "/Value", "string");
        Set<String> unchecked = Set.of("/Table", "/Value");

        assertEquals(Optional.empty(), DashboardLayout.problem(table, Map.of(), unchecked));
        assertEquals(Optional.empty(), DashboardLayout.problem(value, Map.of(), unchecked));
        Optional<String> takeOff = Optional.of("is published: take it off the list");
        assertEquals(takeOff, DashboardLayout.problem(table, Map.of("/Table/errors", "string[]"), unchecked));
        assertEquals(takeOff, DashboardLayout.problem(value, Map.of("/Value", "string"), unchecked));
    }

    private static Tile tile(String type, String topic, String dataType) {
        return new Tile("Tab", "Title", type, topic, dataType, 0, 0, 1, 1, Map.of());
    }

    /** The field game, its origin and the robot size are repeated on each map: change them together. */
    @Test
    void everyMapUsesTheSameFieldAndRobotSize() throws IOException {
        List<Tile> maps =
                DashboardLayout.tiles().stream().filter(tile -> tile.type().equals("Field")).toList();
        assertEquals(3, maps.size());
        for (Tile map : maps) {
            assertEquals(TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS, map.properties().get("robot_length"));
            assertEquals(TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS, map.properties().get("robot_width"));
        }
        for (String setting :
                List.of("field_game", "coordinate_system", "field_rotation")) {
            // A setting left out of every map is null on all of them, which the count below allows.
            for (Tile map : maps) {
                assertNotNull(map.properties().get(setting), map.title() + " has no " + setting);
            }
            assertEquals(
                    1,
                    maps.stream()
                            .map(map -> map.properties().get(setting))
                            .collect(Collectors.toSet())
                            .size(),
                    setting + " differs between the maps");
        }
        assertEquals(
                "wall_blue",
                maps.get(0).properties().get("coordinate_system"),
                "this code measures from the blue corner");
    }
}
