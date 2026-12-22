# Testy CAD export checklist

For the CAD lead. Print this, fill in the blanks from Testy's Onshape assembly, and hand the sheet
to the programmers. Nothing here is deployed to the robot; programmers type the numbers into code
and review them.

Date: ____________ Onshape version or microversion: ________________ Filled in by: ____________

## Frame rules (read first)

- **Robot frame:** origin at the robot center, on the floor. +X forward, +Y left, +Z up.
  Center means the middle of the frame perimeter in X and Y (not the center of mass).
- **Easiest way:** in Onshape add a mate connector (or a part-studio origin) at that point and
  measure everything from it. Say which one you used: ____________________
- **Units:** give lengths in **inches or millimeters, say which**. The code converts. Mass in kg or
  lb, say which. Angles in degrees.
- **Pitch is positive when the camera tilts DOWN.** Yaw is positive counter-clockwise seen from
  above (0 = facing forward, 90 = facing left, 180 = facing backward). Roll is positive clockwise
  seen from behind the camera.
- Measure to the **camera sensor / lens center**, not the case. For a rotated camera, read the
  angles from the camera's mate connector (Z out of the lens), not by eye.

## What a STEP file can and cannot give us

A STEP export of the whole assembly (Onshape: right click the Assembly tab, Export, STEP) lets
the programmers pull a lot out without you:

- **From STEP:** geometry and part positions, so module positions, bumper outline, wheel diameter
  and the AdvantageScope 3D model (we convert STEP to glTF). Camera mount poses too, **if the
  camera parts are named** (for example `Center_Cam`, `Back_Cam`, `Limelight`, matching the
  PhotonVision names) and the robot origin is at center-floor.
- **Still read from Onshape:** mass, center of mass and moment of inertia (STEP has no materials or
  mass), gear ratios and motor types (not geometry), and any named mate or camera frames whose
  Z axis points out of the lens (STEP only keeps the part's own frame, which may not match).

When you export STEP: put the assembly origin at the robot center on the floor (+X forward, +Y
left, +Z up), name each camera part, and say the units. Then fill in only sections 2 and 3's mass
and ratio rows by hand, and check the camera rows if the parts are not named.

## 1. Cameras (fills `VisionConstants.java`)

One row per camera: 2 or 4 PhotonVision cameras (`PHOTON_CAMERAS`) plus the optional Limelight
(`LIMELIGHT`). The name must match the PhotonVision UI exactly (or `limelight`).

| Camera name | x fwd | y left | z up | roll | pitch (down +) | yaw |
| --- | --- | --- | --- | --- | --- | --- |
| | | | | | | |
| | | | | | | |
| | | | | | | |
| | | | | | | |
| Limelight | | | | | | |

Also note for each: camera model and lens, and whether it is rigidly bolted (a flexing mount ruins
the numbers). Still to do at the robot: run the transform check in the
[first-day test plan](first-day-test-plan.md) (View button), which compares the CAD mount to what the
camera actually sees. Hand-tuned pitches were the vision bug before; CAD plus that check replaces
them.

## 2. Mass and inertia (fills `DriveConstants.java` and `pathplanner/settings.json`)

Both files hold the same numbers and must be changed together. The `settings.json` references
below all point to [`src/main/deploy/pathplanner/settings.json`](../src/main/deploy/pathplanner/settings.json).

| Value | Code name | In code now | From CAD |
| --- | --- | --- | --- |
| Total mass with battery and bumpers (kg) | `ROBOT_MASS_KG`, settings `robotMass` | 74.088 (placeholder) | |
| Moment of inertia about the vertical (Z) axis through the center of mass (kg·m²) | `ROBOT_MOI`, settings `robotMOI` | 6.883 (placeholder) | |
| Center of mass x, y, z from the robot center (for tip and sim checks) | none yet | | |

Use Onshape's Mass properties on the full assembly. Check it includes the battery, bumpers, wiring
and SystemCore, which are often missing from CAD. Add them as simple blocks if so.
**Still weigh the real robot.** CAD mass is usually 5 to 15 percent low; the scale number wins. MOI
stays the CAD number unless someone does a swing test.

## 3. Drivetrain geometry (fills `TunerConstants.java` and `settings.json`)

| Value | Code name | In code now | From CAD |
| --- | --- | --- | --- |
| Module wheel-center positions, each of FL, FR, BL, BR: x and y | `kFrontLeftXPos`, `kFrontLeftYPos`, and so on; settings `flModuleX`... | ±10.75 in (square) | |
| Wheelbase (front to back) and trackwidth (left to right), center to center | settings `robotTrackwidth` | 0.5461 m trackwidth | |
| Wheel diameter, new tread | `kWheelRadius` (half of this), settings `driveWheelRadius` | 2 in radius | |
| Drive gear ratio (motor turns per wheel turn) | `kDriveGearRatio`, settings `driveGearing` | 6.746 | |
| Steer gear ratio (motor turns per module turn) | `kSteerGearRatio` | 12.8 | |
| Module model and gear stage (for the ratios above) | none | | |
| Drive and steer motor type | `DRIVE_MOTOR`, `STEER_MOTOR` | Kraken X60 FOC | |

Take positions from the **wheel contact center** (the vertical axis of each swerve pivot), signed:
front-left is +x, +y; front-right is +x, −y; back-left is −x, +y; back-right is −x, −y.
**Still measure at the robot:** the wheel radius (run Drive Wheel Radius Characterization; worn
tread is smaller than CAD) and the CANcoder offsets, which come from Tuner X, never from CAD.

## 4. Bumpers (fills `pathplanner/settings.json` and `TeleopTuning.java`)

| Value | Code name | In code now | From CAD |
| --- | --- | --- | --- |
| Outside length, bumpers on (m) | settings `robotLength`, `ROBOT_LENGTH_WITH_BUMPERS_METERS` | 0.84 | |
| Outside width, bumpers on (m) | settings `robotWidth`, `ROBOT_WIDTH_WITH_BUMPERS_METERS` | 0.84 | |
| Bumper center offset from robot center, x and y | `bumperOffsetX`, `bumperOffsetY` | 0, 0 | |
| Frame perimeter length × width (for the rule check) | none | | |

## 5. Other things worth recording

- Pigeon 2 position and which way its arrow points (must be flat, arrow forward).
- Anything that sticks out past the bumpers, and the height of the tallest part.
- Floor to bottom of the frame (ground clearance), if under 2 in.
- Mechanisms, once Testy has any (arm length and pivot, elevator travel, soft limits). Hold these
  for the comp bot, whose mechanisms are still placeholders.

## 6. 3D model for AdvantageScope (optional)

1. Export the assembly as **glTF/GLB** (Onshape: right click the Assembly tab, Export, glTF). A
   lightweight version is better: hide fasteners and wiring, or export a simplified configuration.
2. Name the file `model.glb`. Put it in a folder named `Testy` (the robot name).
3. Add a `config.json` in that folder with the robot's name and any rotation or position needed so
   the model sits upright with the front facing +X. Programmers do this step: open the model in
   AdvantageScope, then adjust until the wheels touch the floor. AdvantageScope's
   [3D field docs](https://docs.advantagescope.org/tab-reference/3d-field) have the config format.
4. Put the folder in AdvantageScope's assets folder (File menu, Show assets folder).
5. Optional: list each camera in the config with the same x/y/z and angles as section 1, so the
   camera frustums show in 3D and can be checked against the vision logs.

Do not commit the model to the repo without asking: GLB files are large.

## Hand-off

Give the filled sheet to a programmer and include a screenshot of the mate connector used as the
origin. The programmer updates the code in a pull request and ticks the matching rows in the
[first-day checklist](first-day-checklist.md) section 2 only after the robot measurement agrees.
