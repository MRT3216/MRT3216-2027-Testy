// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import io.avaje.json.mapper.JsonMapper;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.Set;

/** Reads the Elastic dashboard layout in the deploy folder, for the tests that check it. */
final class DashboardLayout {
    private DashboardLayout() {}

    static final Path FILE = Path.of("src/main/deploy/elastic/elastic-layout.json");

    /**
     * Topics the simulated robot in {@link RobotSimTest} does not publish. Keep this short: a tile
     * whose topic is listed here can break without a test failing.
     */
    static final Set<String> NOT_IN_THE_SIM_TEST =
            Set.of(
                    // Recorded once by Lib's MrtRobot at startup, which the test does not run.
                    "/AdvantageKit/RealMetadata/BuildDate",
                    "/AdvantageKit/RealMetadata/GitBranch",
                    "/AdvantageKit/RealMetadata/GitDirty",
                    "/AdvantageKit/RealMetadata/GitSHA",
                    // Written when a return-check auto ends.
                    "/AdvantageKit/RealOutputs/Auto/ReturnCheck/ErrorDegrees",
                    "/AdvantageKit/RealOutputs/Auto/ReturnCheck/ErrorMeters",
                    // Written 2 s after the driver presses View for the camera mount check.
                    "/AdvantageKit/RealOutputs/Vision/TransformCheck/Back_Cam/RotationErrorDeg",
                    "/AdvantageKit/RealOutputs/Vision/TransformCheck/Back_Cam/TranslationErrorCm",
                    "/AdvantageKit/RealOutputs/Vision/TransformCheck/Center_Cam/RotationErrorDeg",
                    "/AdvantageKit/RealOutputs/Vision/TransformCheck/Center_Cam/TranslationErrorCm");

    /**
     * One tile. {@code dataType} is null for tiles that show a whole table (a chooser, the field).
     * Sizes are in pixels.
     */
    record Tile(
            String tab,
            String title,
            String type,
            String topic,
            String dataType,
            double x,
            double y,
            double width,
            double height,
            Map<String, Object> properties) {
        boolean overlaps(Tile other) {
            return tab.equals(other.tab)
                    && x < other.x + other.width
                    && other.x < x + width
                    && y < other.y + other.height
                    && other.y < y + height;
        }
    }

    /**
     * What is wrong with a tile, or empty when nothing is.
     *
     * @param published every topic the robot publishes, with its type
     * @param unchecked topics the robot is not expected to publish here
     */
    static Optional<String> problem(Tile tile, Map<String, String> published, Set<String> unchecked) {
        String type = published.get(tile.topic());
        // Tiles that read a whole table: the one topic in it that they cannot work without.
        String needed =
                switch (tile.type()) {
                    case "Dropdown Chooser" -> "/options";
                    case "Field" -> "/Robot";
                    case "Alerts" -> "/errors";
                    default -> "/";
                };
        boolean isTable = published.containsKey(tile.topic() + needed);
        boolean isPublished = tile.dataType() == null ? isTable : type != null;
        if (unchecked.contains(tile.topic())) {
            return isPublished ? Optional.of("is published: take it off the list") : Optional.empty();
        }
        if (!isPublished) {
            return Optional.of("is not published");
        }
        if (tile.dataType() != null && !tile.dataType().equals(type)) {
            return Optional.of("is " + type + ", the tile expects " + tile.dataType());
        }
        return Optional.empty();
    }

    @SuppressWarnings("unchecked")
    static List<Tile> tiles() throws IOException {
        Map<String, Object> layout =
                JsonMapper.builder().build().fromJsonObject(Files.readString(FILE));
        List<Tile> tiles = new ArrayList<>();
        for (Map<String, Object> tab : (List<Map<String, Object>>) layout.get("tabs")) {
            Map<String, Object> grid = (Map<String, Object>) tab.get("grid_layout");
            if (!((List<?>) grid.get("layouts")).isEmpty()) {
                throw new IOException(tab.get("name") + " has a grouped tile, which these tests cannot read yet");
            }
            for (Map<String, Object> tile : (List<Map<String, Object>>) grid.get("containers")) {
                Map<String, Object> properties = (Map<String, Object>) tile.get("properties");
                tiles.add(
                        new Tile(
                                (String) tab.get("name"),
                                (String) tile.get("title"),
                                (String) tile.get("type"),
                                (String) properties.get("topic"),
                                (String) properties.get("data_type"),
                                number(tile, "x"),
                                number(tile, "y"),
                                number(tile, "width"),
                                number(tile, "height"),
                                properties));
            }
        }
        return tiles;
    }

    private static double number(Map<String, Object> tile, String key) {
        return ((Number) tile.get(key)).doubleValue();
    }
}
