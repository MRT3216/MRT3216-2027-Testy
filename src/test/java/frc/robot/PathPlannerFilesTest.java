// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.path.PathPoint;
import frc.robot.constants.VisionConstants;
import java.io.File;
import java.util.ArrayList;
import java.util.List;
import org.junit.jupiter.api.Test;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;

/**
 * Loads every PathPlanner path and auto in {@code src/main/deploy/pathplanner} the way the robot
 * does, so a broken or renamed file fails the build instead of the auto on the field.
 */
class PathPlannerFilesTest {
    /** How far apart two path ends may be and still count as the same spot. */
    private static final double SAME_SPOT_METERS = 0.01;

    private static final double SAME_HEADING_DEGREES = 1.0;

    private static final File DEPLOY = new File("src/main/deploy/pathplanner");

    /** Autos that must end where they start (used by TestAutos.returnToStartCheck). */
    private static final List<String> RETURN_TO_START_AUTOS =
            List.of("Test - Out and Back", "Test - S Curve and Back");

    private static List<String> names(String folder, String extension) {
        File[] files = new File(DEPLOY, folder).listFiles((dir, name) -> name.endsWith(extension));
        List<String> names = new ArrayList<>();
        if (files != null) {
            for (File file : files) {
                names.add(file.getName().substring(0, file.getName().length() - extension.length()));
            }
        }
        return names;
    }

    private static PathPoint last(PathPlannerPath path) {
        return path.getPoint(path.numPoints() - 1);
    }

    @Test
    void everyPathLoadsAndStaysOnTheField() throws Exception {
        List<String> paths = names("paths", ".path");
        assertFalse(paths.isEmpty(), "No paths found in " + DEPLOY);
        double length = VisionConstants.FIELD.getFieldLength();
        double width = VisionConstants.FIELD.getFieldWidth();
        for (String name : paths) {
            PathPlannerPath path = PathPlannerPath.fromPathFile(name);
            for (PathPoint point : path.getAllPathPoints()) {
                Translation2d p = point.position;
                assertTrue(
                        p.getX() >= 0 && p.getX() <= length && p.getY() >= 0 && p.getY() <= width,
                        name + " leaves the field at " + p);
            }
        }
    }

    @Test
    void everyAutoLoadsAndItsPathsConnect() throws Exception {
        List<String> autos = names("autos", ".auto");
        assertFalse(autos.isEmpty(), "No autos found in " + DEPLOY);
        for (String name : autos) {
            List<PathPlannerPath> group = PathPlannerAuto.getPathGroupFromAutoFile(name);
            assertFalse(group.isEmpty(), name + " follows no paths");
            for (int i = 1; i < group.size(); i++) {
                Translation2d end = last(group.get(i - 1)).position;
                Translation2d start = group.get(i).getPoint(0).position;
                assertTrue(
                        end.getDistance(start) < SAME_SPOT_METERS,
                        name + ": path " + (i + 1) + " starts " + start + " but the one before ends " + end);
            }
        }
    }

    @Test
    void returnToStartAutosEndWhereTheyStart() throws Exception {
        for (String name : RETURN_TO_START_AUTOS) {
            List<PathPlannerPath> group = PathPlannerAuto.getPathGroupFromAutoFile(name);
            PathPlannerPath first = group.get(0);
            PathPlannerPath lastPath = group.get(group.size() - 1);
            assertTrue(
                    first.getPoint(0).position.getDistance(last(lastPath).position) < SAME_SPOT_METERS,
                    name + " does not end where it starts");
            Rotation2d startHeading = first.getIdealStartingState().rotation();
            Rotation2d endHeading = lastPath.getGoalEndState().rotation();
            assertEquals(
                    0.0,
                    endHeading.minus(startHeading).getDegrees(),
                    SAME_HEADING_DEGREES,
                    name + " does not end facing the way it starts");
        }
    }
}
