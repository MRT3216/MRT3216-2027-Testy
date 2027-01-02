# Testy first-day test plan

The working copy, where students fill in results and leave comments, is the
[Testy 2027 first-day test plan](https://claude.ai/artifact/Xaujde5dGhNRowJ7ZPJRmP) doc. This file is
a snapshot of it from Dec 10, 2026. When the plan changes, update both.

Testy's first sessions on the 2027 code run in eight phases, in order, and each phase must pass
before the next starts. The plan is written for MRT3216-2027-Testy main as of Dec 10, 2026, using
MRT3216-Lib on WPILib 2027 alpha 7. Phase 0 and the CONFIRM values follow the checklist in issue
#28. Print the [first-day checklist](first-day-checklist.md) and take it to the robot: it is the
one-to-two page form of #28 and phases 0 to 3, with the file and line of every value and a space to
write what you measured. Before the first practice, run the code in simulation once (WPILib: Simulate Robot Code) so
everyone knows where the AdvantageScope keys are. It fits one build-season week of practices: 2 h,
5 h and 6 h (see the session schedule near the end).

## How to use this plan

- **One student drives the laptop, one writes results.** Every measured number goes in the results
  log at the end, with the date and the git SHA (AdvantageScope shows it under metadata, `GitSHA`).
- **Pass/fail.** Each step ends with a **Pass** line. If a step fails, stop, fix the cause and
  repeat that step. Do not tune around a failure in a later phase.
- **Change code, then commit.** Every value you change (offsets, gains, mounts, k values) gets
  committed with a short message saying what was measured. A dirty deploy shows as
  `GitDirty: Uncommitted changes` in the log, which makes logs hard to trust later.
- **SystemCore facts.** Read the Lib's [SystemCore notes](https://github.com/MRT3216/MRT3216-Lib/blob/main/docs/systemcore-notes.md)
  before the first session: analog is 3.3 V, the four USB ports share one bus, the built-in IMU
  drifts (heading comes from the Pigeon 2), and a CANivore link drop can zero every drive reading.
- **Safety.** Robot on blocks for phases 1 to 3. One person holds the disable (Enter on the Driver
  Station, or the space bar for e-stop) whenever the robot is enabled. Clear the area before
  enabling on the floor.
- **Wait 10 seconds after the robot code starts before you enable.** Do this after every deploy and
  every restart.
- **If a motor keeps going when it should have stopped, disable at once.** Then restart the robot
  code, wait 10 seconds and only then enable. Enabling again without a restart can start the motor
  again. The cause is a fault in the motor maker's software (Phoenix 26.70.0-alpha-2), seen only in
  simulation so far. The restart should clear it, but that has not been tested.
- **Keep the Orange Pis unplugged** until someone has confirmed that their PhotonVision version
  matches the code (`dev-v2027.0.0-alpha-2-88-g14cc2298`). A mismatch can crash the robot code, in
  any phase.
- **Only one update is allowed on Tuesday, Dec 29:** CTRE motors, sensors and the CANivore that are
  older than 26.70 may go to 26.70 (phase 2). Don't update the SystemCore image or WPILib.
- **These steps are for Testy's current versions** (WPILib 2027 alpha 7). If Daniel decides to switch
  Testy to the 2027 beta, follow `docs/beta-switch.md` on branch `claude/project-thread-jrnd0r` for
  versions and updates instead.
- **Logs.** The code writes a `.wpilog` on the robot and publishes live data over NetworkTables.
  Open AdvantageScope, connect to the robot for live data, and download the log after each phase.
  Name the saved log after the phase (for example `phase4-wheel-radius.wpilog`).

**Bring:** laptop with WPILib 2027 alpha 7, AdvantageScope, Phoenix Tuner X and PhotonVision UI
access; tape measure (metric), carpenter's square, painter's tape; a fully charged battery plus two
spares and a battery tester; a bathroom scale; wheel blocks; the printed AprilTags on a flat rigid
backing (or the practice field wall); the calibration ChArUco board.

## Phase 0: Pre-power checks and CONFIRM values

Goal: the code describes the robot that is actually on the cart. Every value below was carried
over from the 2025 Testy code or is a template placeholder. Fill it in from the robot, not from
memory.

| Item | File | Value in code now | How to confirm |
| --- | --- | --- | --- |
| Drive and steer motor type | `DriveConstants.DRIVE_MOTOR`, `STEER_MOTOR` | Kraken X60 (FOC) | Read the motor label. Falcon 500: change to `DCMotor.getFalcon500Foc(1)`. Only affects sim and PathPlanner. |
| CAN bus | `TunerConstants.kCANBus`, `DriveConstants.CAN_FD` | CANivore named `Drivetrain`, CAN FD on | Look for the CANivore on the robot. If the swerve moved to a Systemcore CAN port, change both and set `ODOMETRY_FREQUENCY_HZ` to 100. |
| CAN IDs | `TunerConstants` | FL drive 11, steer 12, CANcoder 13; FR 21/22/23; BL 41/42/43; BR 31/32/33; Pigeon 2 = 14. Set each device to match in Tuner X, by the corner it is on now, **before deploying** (see Phase 1). | Checked live in phase 2. |
| Module positions | `TunerConstants` `k*XPos/YPos` | ±10.75 in from center (21.5 in square) | Measure wheel center to wheel center, front to back and side to side. Half of each is the X and Y. |
| Gear ratios, wheel size | `kDriveGearRatio`, `kSteerGearRatio`, `kWheelRadius` | 6.746:1 drive (L2-style), 12.8:1 steer, 2 in radius | Read the module type and gearing off the module. Wheel radius is measured properly in phase 4. |
| Robot mass | `DriveConstants.ROBOT_MASS_KG` | 74.088 kg (template) | Weigh the robot with battery and bumpers: weigh a person, then the person holding the robot, subtract. |
| Moment of inertia | `DriveConstants.ROBOT_MOI` | 6.883 kg·m² (template) | Estimate: mass × (length² + width²) / 12, using the frame with bumpers. Good enough for PathPlanner to start. |
| Camera names | `VisionConstants.PHOTON_CAMERAS` | `Center_Cam`, `Back_Cam` | Must match the PhotonVision UI names exactly, letter for letter. Add a line per camera for 3 or 4 cameras. |
| Camera mounts | `VisionConstants.PHOTON_CAMERAS` | Center_Cam = 2025 mount, pitched 5° nose down; Back_Cam = placeholder | Take from CAD, then measure by hand as a cross-check. Check the Center_Cam pitch is intended. Verified with the robot in phase 6. |
| Limelight | `VisionConstants.LIMELIGHT_ENABLED`, `LIMELIGHT` | Off; mount is a placeholder | Leave off until phase 6. Set the mount here, not in the Limelight UI. |
| Field layout | `VisionConstants.FIELD_TYPE`, `OFFICIAL_LAYOUT_FILE` | 2026 Rebuilt, welded (built in) | Match the tags you will test against. For the 2027 field, follow the steps in `src/main/deploy/apriltags/README.md`. |
| Practice tag map | `VisionConstants.PRACTICE_TAG_MAP` | Blank (official layout) | Keep blank on main. For tags at your own measured spots, set it on a practice branch only (see `src/main/deploy/apriltags/README.md`). |
| Controller serial | `Constants.EXPECTED_SERIAL` | Blank (low alert) | Copied from the first log in phase 1. |

Also update `src/main/deploy/pathplanner/settings.json` with the same mass, MOI and module
positions (and wheel radius and drive gearing if they change), and measure the bumper size (0.84 m
square is a guess). Put the bumper size in two places: `settings.json`, where a wrong size makes
paths look reachable in the PathPlanner app when they are not, and
`TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS` / `ROBOT_WIDTH_WITH_BUMPERS_METERS`, where it decides
whether the X-button target keeps the robot inside the field. A unit test fails the build when the
code and `settings.json` disagree.

The pre-power checklist, robot off:

- [ ] Battery reads 12.5 V or more on the tester, and the leads are tight (tug test).
- [ ] Main breaker, PDH and all motor breakers seated; no exposed copper.
- [ ] CAN wiring: one continuous chain from Systemcore (or CANivore) through every device to a
  terminator. Wiggle every connector.
- [ ] Pigeon 2 mounted flat and rigid, near the robot center, arrow facing robot forward.
- [ ] Each module: steer spins freely by hand, no wobble, bolts tight, CANcoder magnet seated.
- [ ] Cameras bolted rigid (no flex when pressed), lenses clean, USB cables strain-relieved. Orange
  Pis powered from a regulated supply, not straight from the PDH.
- [ ] Robot on blocks with all four wheels off the ground.

**Pass:** every row of the table is either confirmed or changed in code, and the change is
committed. Write the robot mass and the git SHA in the results log.

## Phase 1: Systemcore bring-up and first deploy

Goal: code deploys, runs without crashing, and logs. Robot stays on blocks and disabled for this
whole phase.

1. Open Systemcore's web page and write its image version in the results log. The code needs
   image 14. If it shows any other version, don't update it: stop and tell Daniel. If it is 14, set
   team number 3216 on the same page.
2. Clone with `git clone --recurse-submodules https://github.com/MRT3216/MRT3216-2027-Testy.git`.
   In a new worktree, or if `lib/` is empty, run `git submodule update --init --recursive`
   from the Testy repo root.
3. Run `./gradlew build` on the laptop. It must finish with no errors before you deploy.
**Before step 4, renumber the devices** to the table in Phase 2, in Tuner X, by the corner each module
is on now, with the robot disabled and no robot code running. Blink each device first. **First change
the drive motor that is now ID 12** (the old back right drive) to its new number: 12 is now the front
left steer motor, so this code would configure and steer with a drive motor, and two motors must never
both be 12. If Tuner X shows no devices until a program runs, stop and tell Daniel.

4. Run WPILib: Deploy Robot Code. Watch the console for `Robot program starting`.
5. Connect the Driver Station and check: communications, robot code and joystick lights are all
   green; battery voltage reads close to the tester.
6. Open AdvantageScope and connect to the robot (live). Look at the log tree.
7. Record Testy's controller serial: copy `RobotSerial` from the log metadata into
   `Constants.EXPECTED_SERIAL` and commit it. Until then a low alert says the serial is not set.
   After that, the code raises a high alert if it ever starts on another robot's controller.

What to look at in AdvantageScope:

- Metadata: `GitSHA` matches your commit and `GitDirty` says `All changes committed`.
- `Drive/Module0` to `Drive/Module3` and `Drive/Gyro` exist and update. `Drive/Gyro/connected` is
  true.
- `Vision/Camera0` and `Vision/Camera1` exist (they may show no tags yet).
- `RealOutputs/LoggedRobot/FullCycleMS` (loop time) stays under 20 ms on average. If it does not,
  `LoggedTracer/<stage>MS` shows which stage (commands, drive, vision) takes the time.
- The Console tab shows no repeating errors.

Check whether Phoenix's own log files (`.hoot`) appear next to the AdvantageKit log. Nothing in the
code turns Phoenix's SignalLogger on or off, so note what you see for issue #28 and decide whether
to keep them.

**Pass:** code runs for 5 minutes disabled with no crash or restart, loop time averages under
20 ms, and a `.wpilog` file is saved that you can open after downloading. If loop time is over
20 ms, note which spikes and when, but continue; fix it before phase 5.

## Phase 2: CAN and device ID checks

Goal: every device the code expects is on the bus, with the right ID and firmware, and in the right
corner. Robot disabled, on blocks.

1. Open Phoenix Tuner X, connect to the robot, and pick the `Drivetrain` CANivore. You should see
   13 devices: 8 TalonFX, 4 CANcoder, 1 Pigeon 2.
2. Write the firmware version of all 13 devices and the CANivore in the results log. The code needs
   26.70. If all show 26.70, change nothing. On Tuesday, Dec 29, any that are older may be updated to
   26.70 in Tuner X, with the robot disabled. Pick 26.70 by hand, never 27, and don't cut the power.
   Write down the new version too. If any shows a version newer than 26.70, or an update fails, stop
   and tell Daniel.
3. For each module, use Tuner X's Blink on the drive motor, steer motor and CANcoder. Confirm the
   blinking device is in the corner the table says:

| Corner | Module log key | Drive | Steer | CANcoder |
| --- | --- | --- | --- | --- |
| Front left | `Drive/Module0` | 11 | 12 | 13 |
| Front right | `Drive/Module1` | 21 | 22 | 23 |
| Back left | `Drive/Module2` | 41 | 42 | 43 |
| Back right | `Drive/Module3` | 31 | 32 | 33 |

4. Check the CANivore bus utilization in Tuner X with the robot code running: note the number.
5. In AdvantageScope, check that every `driveConnected`, `turnConnected` and
   `turnEncoderConnected` under `Drive/Module0` to `3` is true, and `Drive/Gyro/connected` is
   true. The Alerts on the dashboard should show no "disconnected" alerts.
6. Unplug one CANcoder for a moment: its `turnEncoderConnected` should go false and an alert should
   appear. Plug it back in.

**Pass:** 13 devices found, IDs and corners match the table, all `connected` values are true for 5
minutes, no CAN errors in the Driver Station log, and CANivore utilization is under 70%. If a
corner is wrong, fix the ID in Tuner X (not in code) so the code matches the table. **Stop the robot
code first**, with the robot disabled, and never give two devices of the same type the same ID: to swap
two IDs, move one device to an unused ID (such as 60), give the other its number, then finish the first.
Blink each one, then restart the code and repeat steps 3 and 5.

## Phase 3: Wheel offsets, inversions and gyro direction (on blocks)

Goal: every wheel points and spins the way the code thinks, and the gyro agrees with the robot's
rotation. Most "swerve drives crazy" bugs are found here.

**Set up AdvantageScope:** add a Swerve tab with `SwerveStates/Measured` (red) and
`SwerveStates/SetpointsOptimized` (blue), and a Line Graph with `Drive/Gyro/yawPosition` and each
module's `turnPosition`.

### 3a. Encoder offsets

The offsets in code are from 2025. Redo them if any module was rebuilt, swapped or had its CANcoder
magnet moved; otherwise just check them in step 3b.

1. Robot disabled. Turn each wheel by hand to point straight forward, using a straight edge across
   both wheels on each side. Put all bevel gears on the same side (for example, all facing the
   robot's left).
2. Easiest way: run the Tuner X Swerve Project Generator, which reads the offsets for you, and copy
   only the four `k*EncoderOffset` values into `TunerConstants`. Keep the rest of the file as it is
   (the `public` modifiers matter).
3. By hand instead: in Tuner X, read each CANcoder's Absolute Position (rotations). The offset is
   minus that reading.
4. Commit, deploy, and check that each module's `turnPosition` reads 0° ± 2° with the wheels still
   straight.

### 3b. Steer and drive direction

Enable in teleop with someone on the disable.

1. Push the left stick gently forward. All four wheels should point forward and roll so the robot
   would move forward. In the Swerve tab, red and blue arrows overlap and point up.
2. Push left. All wheels point left (90°) and roll left.
3. Twist the right stick left. The wheels form a circle and roll so the robot would turn
   counter-clockwise (seen from above).
4. If one wheel rolls backward while pointing the right way: its drive is inverted. The code uses
   `kInvertLeftSide = false` and `kInvertRightSide = true`. Fix side-wide problems there, single
   wheels by checking that the bevel gear faces the same side as the others (a wheel set 180° off
   rolls backward).
5. If a wheel spins the wrong way to reach its angle, or oscillates: check the steer motor invert
   and `k*EncoderInverted` for that module.

### 3b2. Steer-to-drive coupling

Turning a module's steer also turns its drive wheel a little through the gears (the coupling
ratio, 3.57 in code). The code corrects for it, but the sign can be wrong on the inverted (right)
side.

1. Robot on blocks, robot code disabled. In Tuner X, run one steer motor slowly (a few volts) for
   two full turns while its drive motor stays in neutral. Repeat on each module.
2. Plot each module's `drivePositionRad` while the wheel only steers.

**Pass:** `drivePositionRad` stays flat (changes less than 0.5 rad per full steer turn) on all four
modules. If it moves on the right side only, the coupling sign is wrong there: report it on issue
#28.

### 3c. Gyro direction

1. Robot disabled, lift it off the blocks and rotate it by hand counter-clockwise (seen from above)
   by about 90°.
2. `Drive/Gyro/yawPosition` must increase by about 90°. Clockwise must decrease it.
3. Hold Menu (Start) for half a second to reset the heading. The robot pose heading in
   `Odometry/Robot` should become 0° (blue alliance) with the robot facing away from the driver station.

**Pass:** all wheels read 0° ± 2° when straight; forward, left and counter-clockwise commands make
the expected wheel motion on every module; measured and setpoint arrows overlap within 5° at steady
speed; gyro increases counter-clockwise and reads 90° ± 2° after a measured quarter turn (line it
up against a square tape mark).

## Phase 4: Drive characterization

Goal: measured feedforward, wheel radius, slip current and top speed replace the 2025 numbers. Do
this on the carpet you will test autos on, with a fresh battery (12.5 V or more) for each run. The
routines are in the auto chooser (`Auto Choices`): pick one, then enable in autonomous. Results
print in the Driver Station console when the routine ends or you disable.

**Before you start.** The characterization and SysId routines appear in the chooser only while
`Constants.tuningMode` is `true` (it is now). The drive gains in `TunerConstants` are the 2025
values multiplied by the drive gear ratio, because the lib counts the gear ratio and works in wheel
rotations (kV about 0.84). They are a starting point; 4a replaces them with measured values.

### 4a. Drive feedforward (kS, kV)

1. Clear 8 m in front of the robot. The routine points the wheels forward for 2 s, then ramps
   voltage by 0.1 V per second, so the robot creeps forward and slowly speeds up.
2. Select `Drive Simple FF Characterization`, enable autonomous, and disable after about 15 s or
   before the wall.
3. Copy kS and kV from the console into `driveGains` in `TunerConstants`, replacing the gear-ratio
   expressions with the measured numbers. Run it 3 times and use the average.
4. Start the drive kP near 0.5 (volts per wheel rotation/s of error), then raise it until speed
   tracks well with no buzzing.

**Pass:** 3 runs agree within 10% on kV. With the new gains, in teleop at half stick,
`Drive/Module*/driveVelocityRadPerSec` tracks its setpoint (plot it next to
`SwerveStates/SetpointsOptimized`) within 5% at steady speed.

### 4b. Wheel radius

1. Robot on carpet, 1 m clear all around. Select `Drive Wheel Radius Characterization` and enable
   autonomous.
2. The robot spins in place slowly (up to 0.25 rad/s). Let it turn at least two full turns (about a
   minute), then disable.
3. Copy the printed wheel radius (inches) into `kWheelRadius`. Do it 3 times and average.

**Pass:** 3 runs agree within 0.02 in, and the result is within 0.15 in of the nominal 2 in (worn
tread reads smaller). Note the tread wear in the results log; redo this when tread is replaced.

### 4c. Slip current

1. Put the robot square against a wall, bumpers touching. Drive gently into the wall with the
   stick, slowly increasing.
2. Plot `Drive/Module0/driveCurrentAmps` and `Drive/Module0/driveVelocityRadPerSec`. The slip
   current is the current at the moment velocity jumps up from zero while still pushing the wall.
3. Set `kSlipCurrent` slightly below that number. If the wheels never slip before 120 A, keep
   120 A.

**Pass:** a slip current is measured from at least 2 pushes and agrees within 10 A. Watch the
battery voltage too: if it drops below 8 V during the push, note it and lower the limit.

### 4d. Top speed

1. Full stick forward for 2 s on a long clear stretch (a spotter at the far end).
2. Read the steady value of `SwerveChassisVelocities/Measured` and write it into
   `kSpeedAt12Volts`, scaled to 12 V (measured speed × 12 / applied volts).

**Pass:** top speed within 10% of the theoretical value for the gearing (4.73 m/s now in code).

Optional: the four `Drive SysId` routines give kA as well, for later path-following work. Not
needed for the first day.

## Phase 5: Odometry accuracy check

Goal: with vision off, wheel odometry alone ends close to where the robot really is. This sets the
baseline that vision must correct. Turn vision off for this phase by covering the camera lenses
(or unplugging the Orange Pis), so `Vision/Summary/FusedCount` stays at 0.

**Set up:** mark a start spot with tape: a 30 cm cross, and a line showing the robot's heading. Put
the robot's center on the cross, square to the line. Hold Menu (Start) for half a second so the heading reads 0°. In
AdvantageScope, add a 2D Field tab with `Odometry/Robot`, and a Line Graph with `Odometry/Robot` X,
Y and rotation.

| Test | How | Pass |
| --- | --- | --- |
| Straight line | Drive straight forward 5.00 m (tape mark), stop. Compare `Odometry/Robot` X with the tape. | Within 5 cm (1%). |
| Strafe | Drive sideways 3.00 m, stop. | Within 5 cm, heading change under 2°. |
| Spin | Spin 10 full turns in place, stop facing the start line. | Heading within 2°; position drift under 5 cm. |
| Square loop | Drive a 3 m square back to the cross, field relative, at about half speed. | Ends within 10 cm and 2° of the cross. |
| Driver lap | Drive about 60 s like a match (turns, sprints, stops) and return to the cross. | Ends within 20 cm and 3°. Write the number down: it is the drift vision must fix. |

If straight-line distance is off by a steady percentage, recheck the wheel radius (phase 4b). If
heading drifts during the spin, check the Pigeon mount and run the Pigeon 2 calibration in Tuner X.
If the square ends off in one direction, a module offset is probably a few degrees out (phase 3a).

**Pass:** every row in the table passes. Save the log as `phase5-odometry.wpilog`.

## Phase 6: Vision

Goal: each camera's pose is accurate, on time and trusted by the right amount. This follows the
tuning procedure in the
[PhotonVision layer review and 2027 vision design](https://claude.ai/artifact/LjyAoKk5B5zd5sZpJEZJDn).
Past seasons' vision problems came from guessed trust values and unchecked camera mounts, so do not
skip 6c and 6e. Do each step for every camera.

**AdvantageScope keys:** `Vision/Camera<i>/Accepted`, `/Rejected`, `/RejectReasons`, `/StdDevXY`,
`/LatencySec`, `/TagPoses`, `/RobotToCamera`; totals under `Vision/Summary` (`Accepted`,
`Rejected`, `FusedCount`, `RejectCounts/<reason>`). Camera index follows
`VisionConstants.PHOTON_CAMERAS` order (Center_Cam = 0), then the Limelight last. Use a 3D Field tab
with `Odometry/Robot`, the accepted poses and the tag poses together.

### 6a. PhotonVision setup and calibration

1. On each Orange Pi, update PhotonVision to the build that matches photonlib in the code. Name each
   camera exactly as in `VisionConstants`.
2. Pick the resolution you will use for the season (for example 1600×1304 on OV2311, 1280×800 on
   OV9281). Calibration only applies to that resolution.
3. Focus the lens on a target 2 to 3 m away, then lock it with a drop of glue. Any refocus or knock
   means recalibrating.
4. Calibrate with the ChArUco board, at least 100 images (PhotonVision 2027 requires this). Cover
   the corners and edges of the image, tilt the board up to 45°, and vary distance from 0.5 to 3 m.
5. Set the AprilTag pipeline: 36h11 family, multi-tag on, field layout matching the one in the code
   (`FIELD_TYPE`, or the same `OFFICIAL_LAYOUT_FILE` if one is set). Set
   exposure low (fast) and raise gain until tags are detected at the longest range you need.

**Pass:** mean reprojection error under 0.5 px, with no image above 1 px (delete outliers and
recalibrate). In the PhotonVision 3D view, a tag held at a measured 2.00 m reads 2.00 m ± 2 cm.
Export each calibration and commit it to the repo with the camera name and date.

### 6b. Latency, frame rate and time sync

1. In the PhotonVision UI, check that time sync shows connected to the robot. In AdvantageScope,
   `Vision/Camera<i>/Connected` is true and `FrameAgeSec` stays small; a camera that stops sending
   frames raises a "stalled" alert.
2. With the robot still and a tag in view, check the frame rate in the PhotonVision UI and
   `Vision/Camera<i>/LatencySec` in AdvantageScope.
3. Drive past a tag at about 2 m/s. Plot `Vision/Summary/Accepted` X against `Odometry/Robot` X. If
   vision trails odometry by a gap that grows with speed, the timestamp is wrong.

**Pass:** `LatencySec` between 20 and 60 ms and steady; frame rate steady (at least 30 fps on a Pi
running two cameras); no trailing gap while moving; Orange Pi CPU temperature under 80 °C after 10
minutes.

### 6c. Camera mount (transform) check

The code has a built-in check (see the README, "Camera mount check").

1. Put the robot at a measured spot, square to a tag 1.5 to 2 m away. Measure the robot center
   position on the field with tape, as carefully as you can.
2. Under `/Tuning/TransformCheck`, set `RobotX`, `RobotY`, `RobotDeg`, `TagId` and `Camera` (the
   camera index).
3. In Utility mode, press View on the driver controller. After 2 s, read
   `Vision/TransformCheck/<camera>`: the solved mount, the CAD mount (`Cad`) and the difference
   (`SolvedMinusCad`).
4. Repeat at a second spot (different angle to the tag) to make sure the result is the same.

**Pass:** difference under 1 cm and 1° at both spots: keep the CAD mount. If not, find the cause
(wrong CAD number, sign of pitch or yaw, bent bracket, bad calibration) and fix that. Do not type
the solved numbers in just to make it pass, which is how the 2026 pitch was hand-changed at Boise.

### 6d. Measure trust values (std devs)

The trust model is σ = k · d² / n, where d is the mean distance to the tags and n is the number of
tags. The starting values in `VisionParams.defaults()` are guesses: kMultiTag 0.02, kSingleTag
0.04. This step measures k.

1. Mark spots at 1, 2, 3, 4 and 5 m straight out from a tag, plus 2 and 4 m at 30° off-axis.
   Measure the robot pose at each spot.
2. At each spot, robot still, record 10 s. Do it once seeing one tag, and once seeing two or more
   tags (multi-tag).
3. Export `Vision/Camera<i>/Accepted` from AdvantageScope to CSV. For each spot compute the
   standard deviation of X and Y (scatter) and the mean minus the measured pose (bias).
4. For each spot, k = σ × n / d². Use the largest k across spots that are within the range you will
   use, not the average.
5. Put the measured k values into `VisionConstants.PARAMS` (each is also live-tunable under
   `/Tuning/Vision`).

**Pass:** bias under 3 cm at 1 to 3 m and under 8 cm at 5 m; σ grows roughly with d². If bias is
large but scatter is small, go back to 6c (mount) or 6a (calibration): trust values cannot fix a
bias.

### 6e. Estimator tuning and rejection review

1. Drive a lap with vision on. Then, robot still, push it sideways by hand about 20 cm (simulates a
   collision).
2. Watch `Odometry/Robot`: vision should pull the pose back to the true spot.
3. Check `Vision/Summary/RejectCounts`. In normal driving most rejections should be `TOO_FAR`,
   `YAW_RATE` or `NO_TAGS`. Many `HEADING_MISMATCH`, `OUTSIDE_FIELD` or `Z_ERROR` rejections point to
   a bad mount, bad calibration or bad timestamps.
4. Accuracy check: hold X to drive to 1 m in front of the nearest tag. Do it 5 times from different
   start spots, and mark where the bumper stops each time. Leave the sticks alone: pushing the
   left one past halfway, or the right one past halfway to the side, cancels the drive until X is
   pressed again.

**Pass:** after the push, the pose recovers within 0.5 to 1 s with no visible jitter while still
(jitter means k too small, slow recovery means k too large). Heading never jumps when tags come
into view (the gyro owns heading). `Vision/HeadingCheck/MedianErrorDeg`, the gap between gyro
heading and the heading multi-tag solves see, stays under 5° so `Vision/HeadingCheck/Mismatched`
stays false. If it is large, suspect a camera yaw in the mount or a gyro that was reset facing the
wrong way. The 5 X-button stops land within 2 cm of each other.

### 6f. Limelight comparison (log-only)

1. Mount the Limelight 4 next to one PhotonVision camera with a similar view. Set
   `LIMELIGHT_ENABLED = true` and its mount in `VisionConstants.LIMELIGHT` (the code pushes the
   mount and heading to it).
2. Upload the same field map (`.fmap`, same welded or AndyMark variant) to the Limelight.
3. Run 6d (static) and 6b (moving) for the Limelight at the same spots. Compare X and Y only
   (MegaTag 2 takes its heading from the gyro).

| Measure | PhotonVision camera | Limelight 4 |
| --- | --- | --- |
| Bias at 2 m (cm) |  |  |
| Scatter σ at 2 m, single tag (cm) |  |  |
| Scatter σ at 4 m, multi-tag (cm) |  |  |
| Latency (ms) |  |  |
| Frames accepted while moving (%) |  |  |

**Pass:** the table is filled. The Limelight stays log-only (`withLogOnly(true)`) unless it wins on
a measure that matters for the 2027 game; then turn on its fusion with its own measured kMegatag2.

## Phase 7: First simple auto

Goal: a PathPlanner auto runs, follows the path closely and ends where it should, first without
vision and then with it.

The starter autos are already in the repo (PathPlanner folder "Testing", plus code autos in
`TestAutos`). They all start in the blue alliance zone facing away from the driver station, reset
the pose to their start, and need about 3 m × 2 m clear in front of and to the left of the robot.
The code builds PathPlanner's robot config from `DriveConstants`, so phases 0 and 4 must be done
first.

**Keep the cameras covered** unless the robot is really at the path's start on the field. Every path
auto resets the pose to field (1.0, 2.0), facing 0°. With vision on and the robot anywhere else, the
pose jumps to where it really is and the auto drives toward (1.0, 2.0), at up to full speed.

1. Run `Test - Drive Forward (timed, no path)` first: 1 m/s straight for 2 s, no path, odometry or
   vision. The robot should drive about 2 m straight and stop.
2. Tape the start spot (the cross from phase 5). With cameras covered, run
   `Test - Drive Forward 2m` three times. Measure where the robot stops.
3. Run `Test - Out and Back (return check)` three times. It ends where it started and logs
   `Auto/ReturnCheck/ErrorMeters` and `ErrorDegrees`: how far odometry thinks it ended from the
   start. The tape-to-robot distance is odometry drift. Together they separate "the controller did
   not get there" from "odometry is wrong".
4. Run `Test - S Curve and Back (return check)` three times. It turns the robot 90° while driving.
5. For vision on, move the start cross to field (1.0, 2.0), facing 0° (away from the blue driver
   station), measured in the loaded tag map, with the real tags where that map says. Uncover the
   cameras. Before enabling, check that tags are being accepted and `Odometry/Robot` reads within
   10 cm of (1.0, 2.0) and 0°. Then repeat step 4 three times, checking again before each run. If
   any of this fails, cover the cameras and do not run it.
6. In AdvantageScope, put `Odometry/Trajectory` (the path), `Odometry/TrajectorySetpoint` and
   `Odometry/Robot` on a 2D Field tab for every run.
7. Cover the cameras again. Set the Driver Station to red alliance and run `Test - Drive Forward 2m` once in a clear space.
   The robot should drive the path mirrored for the red side (the code flips with rotational
   symmetry).

**Pass:**

- Robot pose stays within 10 cm of `Odometry/TrajectorySetpoint` for the whole path.
- `Auto/ReturnCheck/ErrorMeters` under 5 cm and `ErrorDegrees` under 2°; the tape check agrees
  within 5 cm; the 3 runs land within 5 cm of each other.
- With vision on, the tape-to-robot distance is the same or smaller, and `Odometry/Robot` never
  jumps more than 5 cm in one loop.
- If tracking lags, raise `PATH_TRANSLATION_PID` kP (10 now) in small steps; if it overshoots or
  wobbles, lower it. Same for rotation (7 now).

Once this passes, raise the speed limits in PathPlanner step by step toward 3 m/s (the paths allow
up to 2 m/s now) and repeat. Testy is then ready for vision-assisted autos and the 2027 game paths.

## Session schedule

The plan fits one build-season week of practices (2 h, 5 h, 6 h, about 13 h). Two groups work in
parallel: a drive group on the robot and a vision group calibrating cameras on the bench, so
calibration never holds the robot up.

| Practice | Drive group (on the robot) | Vision group (bench, then robot) | Done when |
| --- | --- | --- | --- |
| 2 h | Phase 0 (code values filled in beforehand), 1, 2 | 6a: update PhotonVision, name cameras, focus and glue lenses, start calibrating | Code runs and logs; all 13 CAN devices found in the right corners |
| 5 h | Phase 3, 4, 5 | Finish 6a calibration; 6b latency and time sync once the robot drives | Drive base measured and odometry passes; every camera calibrated |
| 6 h | 6c, 6d, 6e together, then phase 7 | Same: both groups on the robot | k values committed; first auto passes with vision on |
| Next week | 6f Limelight comparison, faster autos |  | Comparison table filled |

If a phase fails and runs over, keep the order: the next practice starts where this one stopped,
never skipping ahead to vision on an unchecked drive base.

## Results log

Fill one row per measurement. Commit the final values with the same date.

| Date | Phase | Measurement | Value | Git SHA | Who |
| --- | --- | --- | --- | --- | --- |
|  | 0 | Robot mass with battery and bumpers (kg) |  |  |  |
|  | 0 | Moment of inertia estimate (kg·m²) |  |  |  |
|  | 1 | Systemcore image version |  |  |  |
|  | 1 | Average loop time (ms) |  |  |  |
|  | 2 | Device and CANivore firmware, before and after (need 26.70) |  |  |  |
|  | 2 | CANivore bus utilization (%) |  |  |  |
|  | 3 | Encoder offsets FL / FR / BL / BR (rotations) |  |  |  |
|  | 4a | Drive kS / kV (3-run average) |  |  |  |
|  | 4b | Wheel radius (in) |  |  |  |
|  | 4c | Slip current (A) |  |  |  |
|  | 4d | Top speed at 12 V (m/s) |  |  |  |
|  | 5 | Driver lap drift (cm, °) |  |  |  |
|  | 6a | Reprojection error per camera (px) |  |  |  |
|  | 6b | Latency per camera (ms), fps |  |  |  |
|  | 6c | Mount check difference per camera (cm, °) |  |  |  |
|  | 6d | kMultiTag / kSingleTag per camera |  |  |  |
|  | 6e | X-button stop spread (cm) |  |  |  |
|  | 7 | Auto end error, no vision / with vision (cm, °) |  |  |  |
