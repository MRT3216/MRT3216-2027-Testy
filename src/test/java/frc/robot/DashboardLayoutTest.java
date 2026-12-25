// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import frc.robot.DashboardLayout.Tile;
import frc.robot.constants.TeleopTuning;
import frc.robot.constants.VisionConstants;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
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
