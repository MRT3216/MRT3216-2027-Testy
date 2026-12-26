# AprilTag layout files

AprilTag layouts in the WPILib field layout JSON format (the same format WPICal writes and
PhotonVision imports). Two kinds live here, and they are set separately:

- **Official layout** (`official-*.json`): the season's real field, when our WPILib version is too old
  to have it. Used at events. Set with `VisionConstants.OFFICIAL_LAYOUT_FILE`.
- **Practice map** (any other name): tags on our own practice field. Turned off on a real field. Set
  with `VisionConstants.PRACTICE_TAG_MAP`.

## Official layout: switching to the 2027 field

Our WPILib (2027.1-1.0-beta) ends at the 2026 field, so the 2027 field comes from a file.

1. Download the 2027 layout JSON from WPILib
   ([allwpilib, `fields/src/main/native/resources/org/wpilib/fields/frc`](https://github.com/wpilibsuite/allwpilib/tree/main/fields/src/main/native/resources/org/wpilib/fields/frc)).
   If there are two, take the one the event uses (welded or AndyMark).
2. Copy it here as `official-2027-welded.json` (or `-andymark`). Don't convert or edit it: this code uses
   WPILib's coordinates, measured from the center of the field with +X toward the blue drivers. A file
   measured from the blue corner, as WPILib's were up to 2027 alpha 8, is refused.
3. In `VisionConstants`, set `OFFICIAL_LAYOUT_FILE` to the new file name, and type
   `OFFICIAL_TAG_COUNT`, `OFFICIAL_LENGTH_METERS` and `OFFICIAL_WIDTH_METERS` from the game manual or
   field drawings, not from the file. The size must match within 1 cm.
4. Run `./gradlew build`. It fails and shows the file's **fingerprint**, a short code for the field size and
   every tag's position. Set `OFFICIAL_LAYOUT_FINGERPRINT` to it and build again. `OfficialFieldTest`
   checks the tag count, field size, origin and fingerprint.
5. Have a second person check it, because no test knows where the tags really are:
   - Download WPILib's file again, and see that the fingerprint is the same.
   - Look up one tag on the blue wall in the field drawings. In the file its `x` should be close to half
     the field length, and it should face away from the blue drivers (yaw 180 degrees). Then check two
     tags in other places, by ID.
6. Upload the same file to every PhotonVision coprocessor: the coprocessor works out multi-tag positions
   itself, in whatever coordinates its file uses. Then
   check its AprilTag Field Layout card. The Limelight needs the matching `.fmap`.
7. Check whether the new field is rotated or mirrored between alliances. `RobotContainer` sets
   `ROTATIONAL`, and BLine has its own setting (see `AllianceFlipUtil` in the lib).

If the file is missing, broken, not named `official-*.json`, or has the wrong tag count, size,
origin or fingerprint, the code falls back to the built-in 2026 field and keeps vision and
drive-to-tag off, on or off the field, with a high alert that says what is wrong. Driving still works.

## Practice tag maps

To use one, set `VisionConstants.PRACTICE_TAG_MAP` to its file name, on a practice branch only.
Keep it blank on main.

Safety: if the robot connects to a real field (FMS attached) while a practice map is loaded,
vision stops correcting the pose and the X-button drive-to-tag is disabled until the code restarts,
with a high alert. A practice map that is set but missing, broken or not a plain `.json` file name
in this folder falls back to the official map and turns both off at once, on or off the field, since
the coprocessors may still hold the practice layout. The loaded map is logged under
`Vision/TagMap/Name`.

Going back to the official field: first upload the official layout to every PhotonVision
coprocessor (and the official `.fmap` to the Limelight) and check each one's AprilTag Field Layout
card, then clear `PRACTICE_TAG_MAP` and redeploy. Clearing the setting alone turns vision back on
while a coprocessor may still compute poses from the practice layout.

Writing a map:

- `field-dimensions`: the size of the practice area in meters. Vision rejects poses outside it.
- `field-tags`: each tag's `ID` and `pose`. The translation is the tag center in meters from the
  center of the practice area, with x along its long side toward the blue wall, y to the left of that,
  z up. A map measured from a corner is refused. The rotation is the way the tag
  faces, as a quaternion; for a vertical tag facing yaw angle a: W = cos(a/2), Z = sin(a/2), X = Y = 0.
- Upload the same map to every PhotonVision coprocessor (Settings, Device Control, Import Settings,
  AprilTag Layout), and the matching `.fmap` to the Limelight if it is on.

`practice-example.json` shows the format; it is not a real field. Name real maps after the place
and commit them with the date and how they were measured (tape measure or WPICal).
