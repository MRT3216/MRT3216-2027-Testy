# Testy first SystemCore day: printable checklist

> **This is the WPILib beta branch.** For versions, firmware and images, [beta-switch.md](beta-switch.md) is
> right. Lines here that name firmware 26.70 are for the current versions (`main`).

Print this and keep it at the robot. It is the short form of issue #28 and of phases 0 to 3 of the
[first-day test plan](first-day-test-plan.md), which has the full steps and pass criteria. Read the
Lib's [SystemCore notes](https://github.com/MRT3216/MRT3216-Lib/blob/main/docs/systemcore-notes.md)
before you start. Agents never deploy: people deploy at the robot.

**Printed before December 26, 2026? Throw it away and print this one:** the firmware rule changed.
Updating CTRE firmware to 26.70 (section 4) is the only update allowed. No SystemCore image or WPILib
update. This sheet is for Testy's current versions (WPILib 2027 alpha 7). If Daniel switches Testy to
the 2027 beta, follow `docs/beta-switch.md` on branch `claude/project-thread-jrnd0r` for versions and
updates instead.

Date: ______________ Git SHA deployed: ______________ Laptop driver: ______________ Writer: ______________

## 1. Robot off, on blocks

- [ ] Battery 12.5 V or more on the tester, leads tight (tug test). Two charged spares ready.
- [ ] Main breaker, PDH and motor breakers seated; no exposed copper.
- [ ] CAN: one chain from the CANivore through every device to a terminator; every connector wiggled.
- [ ] Orange Pis unplugged until their PhotonVision version is confirmed to match the code.
- [ ] Pigeon 2 flat and rigid near the robot center, arrow pointing robot forward.
- [ ] Each module: steer turns freely by hand, no wobble, bolts tight, CANcoder magnet seated.
- [ ] SystemCore mounted on metal (it runs hot on wood). Analog sensors are 3.3 V safe.
- [ ] Cameras bolted rigid, lenses clean, cables strain-relieved; Orange Pis on a regulated supply.
- [ ] All four wheels off the ground. One person owns the disable (Enter; space bar = e-stop).

## 2. Values to confirm (issue #28)

Measure each value, write it in the last column, then change it in code and commit. Line numbers
are for main on Dec 21, 2026; search for the name if they have moved. The `settings.json` rows refer
to [`src/main/deploy/pathplanner/settings.json`](../src/main/deploy/pathplanner/settings.json).

| ✓ | What | Where in code | In code now | Measured / confirmed |
| --- | --- | --- | --- | --- |
| [ ] | Drive and steer motor type | `DriveConstants.java:22-24` and `settings.json:22` (drive motor) | Kraken X60 FOC | |
| [ ] | Robot mass, with battery and bumpers (kg) | `DriveConstants.java:30` and `pathplanner/settings.json:16` | 74.088 | |
| [ ] | Moment of inertia (kg·m²): mass × (L² + W²) / 12 | `DriveConstants.java:33` and `settings.json:17` | 6.883 | |
| [ ] | Bumper size, length × width (m) | `settings.json:2-3` and `TeleopTuning.java:39-41` | 0.84 × 0.84 | |
| [ ] | Module positions, half of wheel-center spacing (in) | `TunerConstants.java:143-177` and `settings.json:18, 25-32` | ±10.75 (±0.27305 m, trackwidth 0.5461 m) | |
| [ ] | Drive / steer gear ratio, wheel size | `TunerConstants.java:90-92` and `settings.json:19-20` (drive ratio, wheel radius) | 6.746 / 12.8, 2 in (0.0508 m) | |
| [ ] | CAN bus name, CAN FD | `TunerConstants.java:79`, `DriveConstants.java:42` | `Drivetrain`, FD on | |
| [ ] | Pigeon 2 CAN ID | `TunerConstants.java:97` | 14 | |
| [ ] | Camera names, exactly as in the PhotonVision UI | `VisionConstants.java:95-110` | `Center_Cam`, `Back_Cam` | |
| [ ] | Center_Cam mount; pitch is +5° (nose down): intended? | `VisionConstants.java:98-104` | 2025 mount | |
| [ ] | Back_Cam mount (placeholder) | `VisionConstants.java:106-110` | −10 in x, 12 in z, −15° pitch | |
| [ ] | Field layout matches the tags you test against | `VisionConstants.java:32` and `:41` | 2026 Rebuilt, welded (built in) | |
| [ ] | Practice tag map stays blank on main | `VisionConstants.java:72` | `""` | |
| [ ] | Controller serial (`RobotSerial` in the log metadata) | `Constants.java:30` | `""` (low alert) | |

Where a row names `settings.json` and a Java file, change both: a unit test (`PathPlannerRobotModelTest`)
fails the build when they disagree.

If the swerve ever moves off the CANivore onto a SystemCore CAN port: CAN FD off and
`ODOMETRY_FREQUENCY_HZ` (`DriveConstants.java:39`) to 100.

## 3. First deploy (robot disabled, on blocks)

After every deploy or code restart, wait 10 seconds before anyone enables. If a motor keeps going,
disable, restart the code and wait 10 seconds again.

- [ ] SystemCore image version: ________ (needs 2027.1; see [beta-switch.md](beta-switch.md))
- [ ] `./gradlew build` passes, then WPILib: Deploy; console shows `Robot program starting`.
- [ ] Driver Station: communications, code and joystick all green; voltage close to the tester.
- [ ] AdvantageScope metadata: `GitSHA` matches and `GitDirty` says `All changes committed`.
- [ ] Serial copied from `RobotSerial` into `EXPECTED_SERIAL` and committed.
- [ ] Loop time `RealOutputs/LoggedRobot/FullCycleMS` average under 20 ms: ______ ms
- [ ] Runs 5 minutes disabled with no crash; the `.wpilog` downloads and opens.
- [ ] Phoenix `.hoot` files next to the `.wpilog`? Yes / No. Keep them? ________ (note on #28)

## 4. CAN devices (Phoenix Tuner X, `Drivetrain` CANivore)

- [ ] 13 devices: 8 TalonFX, 4 CANcoder, 1 Pigeon 2.
- [ ] **Which steps?** On the WPILib beta, follow [beta-switch.md](beta-switch.md) (firmware 27.0.x) and skip the
  next three lines. They are for the current versions (`main`).
- [ ] Firmware on all 13: ________ and on the CANivore: ________ (needs 26.70; if so, change nothing)
- [ ] Tuesday, Dec 29 only: any that are older may be updated to 26.70 in Tuner X, robot disabled. Pick
  26.70 by hand, **never 27**. Don't cut the power. New versions: ________
- [ ] Any newer than 26.70, or an update fails: stop and tell Daniel.
- [ ] Blink confirms each corner (fix wrong IDs in Tuner X, not in code, with the robot code stopped; never two
  devices of one type on one ID, so swap through an unused ID such as 60):

| Corner | Log key | Drive | Steer | CANcoder | ✓ |
| --- | --- | --- | --- | --- | --- |
| Front left | `Drive/Module0` | 11 | 12 | 13 | [ ] |
| Front right | `Drive/Module1` | 21 | 22 | 23 | [ ] |
| Back left | `Drive/Module2` | 41 | 42 | 43 | [ ] |
| Back right | `Drive/Module3` | 31 | 32 | 33 | [ ] |

- [ ] Every `connected` input true for 5 minutes; no "disconnected" alerts. CANivore use: ____ % (under 70)

## 5. Wheels and gyro (on blocks)

- [ ] Encoder offsets (rotations, `TunerConstants.java:139/150/161/172`). Copy only these four from
  the Tuner X generator. FL ______ FR ______ BL ______ BR ______
- [ ] Wheels straight: every `turnPosition` reads 0° ± 2°.
- [ ] **After every code start or restart, before anyone touches the stick:** point the robot away from
  the drivers, wait for the alliance to show, then press Menu (Start). Facing away from the
  driver station, the heading then reads 180° on blue and 0° on red. Until then, stick forward can drive it toward you.
- [ ] Stick forward, left and twist left: every wheel points and rolls the right way.
- [ ] Steer-to-drive coupling: steer each module two turns in Tuner X; `drivePositionRad` moves
  under 0.5 rad per turn. Right side flat too? Yes / No (coupling 3.57, `TunerConstants.java:88`)
- [ ] Gyro: a quarter turn counter-clockwise raises `Drive/Gyro/yawPosition` by 90° ± 2°.

## 6. Later in the week (phase 4)

- [ ] Slip current, pushing into a wall (A), replaces 120 at `TunerConstants.java:60`: ______
- [ ] Drive kS / kV, wheel radius, top speed: in the plan's results log.

When the sheet is filled in, post a photo of it on issue #28. Claude then writes one constants PR
with the confirmed values.
