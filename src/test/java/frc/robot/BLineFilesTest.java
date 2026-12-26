// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import bline.path.Path;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.VisionConstants;
import java.io.File;
import java.nio.file.Files;
import java.util.List;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.mrt3216.lib.auto.BLinePaths;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Translation2d;

/** The BLine path files load, stay on the field, and the out-and-back pair meets at both ends. */
class BLineFilesTest {
    private static final File AUTOS = new File("src/main/deploy/autos");
    private static final double SAME_SPOT_METERS = 0.01;

    @BeforeAll
    static void setFieldSize() {
        AllianceFlipUtil.configure(
                VisionConstants.FIELD.getFieldLength(),
                VisionConstants.FIELD.getFieldWidth(),
                AllianceFlipUtil.Symmetry.ROTATIONAL);
    }

    @Test
    void everyPathLoadsAndStaysOnTheField() {
        File[] files = new File(AUTOS, "paths").listFiles((dir, name) -> name.endsWith(".json"));
        assertNotNull(files);
        assertFalse(files.length == 0, "No paths found in " + AUTOS);
        double length = VisionConstants.FIELD.getFieldLength();
        double width = VisionConstants.FIELD.getFieldWidth();
        for (File file : files) {
            Path path = BLinePaths.load(AUTOS, file.getName());
            assertTrue(path.isValid(), file.getName() + " is not valid");
            for (Translation2d p : path.getTranslations()) {
                assertTrue(
                        FieldFrame.CURRENT.contains(p.getX(), p.getY(), length, width, 0.0),
                        file.getName() + " leaves the field at " + p);
            }
        }
    }

    /** BLine brakes at kP times the speed. Above the limit it cannot, and the robot passes the end. */
    @Test
    void theRobotCanBrakeAsHardAsThePathGainAsks() throws Exception {
        double speed = limit("default_max_velocity_meters_per_sec");
        double acceleration = limit("default_max_acceleration_meters_per_sec2");
        assertTrue(speed > 0.0);
        assertTrue(DriveConstants.PATH_TRANSLATION_KP * speed < acceleration);
    }

    private static double limit(String key) throws Exception {
        String config = Files.readString(new File(AUTOS, "config.json").toPath());
        Matcher value = Pattern.compile("\"" + key + "\"\\s*:\\s*([0-9.]+)").matcher(config);
        assertTrue(value.find(), key);
        return Double.parseDouble(value.group(1));
    }

    @Test
    void theOutAndBackPairsEndWhereTheyStart() {
        assertPairMeets("S Curve", "S Curve Return");
        assertPairMeets("Forward 2m", "Back 2m");
    }

    private static void assertPairMeets(String outName, String backName) {
        Path out = BLinePaths.load(AUTOS, outName);
        Path back = BLinePaths.load(AUTOS, backName);
        Pose2d start = out.getAuthoredStartPose().orElseThrow();
        Pose2d turnaround = back.getAuthoredStartPose().orElseThrow();
        List<Translation2d> outPoints = List.of(out.getTranslations().toArray(Translation2d[]::new));
        List<Translation2d> backPoints = List.of(back.getTranslations().toArray(Translation2d[]::new));
        assertEquals(0.0, outPoints.getLast().getDistance(turnaround.getTranslation()), SAME_SPOT_METERS);
        assertEquals(0.0, backPoints.getLast().getDistance(start.getTranslation()), SAME_SPOT_METERS);
    }
}
