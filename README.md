# MRT3216-2027-Testy

Robot code for **Testy**, FRC Team 3216's swerve test robot: a drive base with cameras, used to
test vision and autos on the 2027 control system (Systemcore) before the competition robot exists.
The competition robot's repo starts from this one.

> **Beta branch, run only in simulation so far.** This branch is on the WPILib beta, Commands v3 and BLine. On the
> robot: start it disabled only, and don't enable yet. `docs/beta-switch.md` has the steps, `lib/docs/wpilib-beta.md` what changed.

- WPILib **2027.1-1.1-beta**, Java 25, Commands v3
- AdvantageKit logging and replay, Phoenix 6 swerve, BLine, PhotonVision (+ optional
  Limelight for comparison)
- Shared code (drive, vision, autos, utilities) comes from [MRT3216-Lib](https://github.com/MRT3216/MRT3216-Lib) in the
  `lib/` submodule

## Getting started

```bash
git clone --recurse-submodules https://github.com/MRT3216/MRT3216-2027-Testy.git
```

If `lib/` is empty (cloned without `--recurse-submodules`), run
`git submodule update --init --recursive`. The build tells you this too.

The full submodule cheat sheet (pulling, updating the lib, changing lib code) is in
`lib/README.md`.

## Where things are

| Path | What |
|---|---|
| `src/main/java/frc/robot/RobotContainer.java` | Picks real, sim or replay hardware; button bindings; auto chooser |
| `src/main/java/frc/robot/generated/TunerConstants.java` | Swerve CAN IDs, offsets, gear ratios, gains (Tuner X format) |
| `src/main/java/frc/robot/constants/DriveConstants.java` | Motor type, path-following gains |
| `src/main/java/frc/robot/constants/VisionConstants.java` | Cameras, field layout, allowed tags, vision trust values |
| `src/main/java/frc/robot/auto/TestAutos.java` | The autos |
| `src/main/deploy/autos/` | BLine paths and their speed limits |
| `src/main/deploy/elastic/` | Elastic dashboard layout (see [Dashboard](#dashboard)) |
| `lib/` | MRT3216-Lib |

## Controls (driver, port 0)

Until the robot is first enabled, it takes its front to face away from our drivers when the Driver
Station first shows red, or changes alliance. If red first shows after it was enabled, it turns its
heading 180 degrees once; if A was held, press it again. During an auto it waits until the auto ends, also
when the auto set the heading: that start was for blue. A heading that a camera confirmed always stays. If
the robot stands another way, or the alliance changed after it was enabled, point its front away from the drivers
and press Start.

| Input | Action |
|---|---|
| Left stick | Drive (field relative) |
| Right stick X | Turn |
| A (hold) | Hold heading, snapped to the nearest 45 degrees |
| B (hold) | Lock wheels in an X. A, X and Start do nothing while B is held |
| X (hold) | Drive to 1 m in front of the nearest AprilTag that faces the robot (vision accuracy check) |
| Start | Reset heading: robot front faces away from our driver station |
| View | Camera mount check (see below) |

X does nothing until a camera has confirmed the robot's position and heading within the last second,
and the Driver Station prints why. `Vision/Confirmation` in the log shows whether the position is confirmed.

## Dashboard

The drive team's dashboard is [Elastic](https://github.com/Gold872/elastic_dashboard), with the layout in
`src/main/deploy/elastic/elastic-layout.json`. It needs Elastic 2027 (made with 2027.0.0-beta1). In
Elastic choose **File > Open Layout**, pick that file, and turn on **Settings > Lock Layout** so a
bumped touchpad can't move a tile. Changing tabs is manual: click **Drive** before enabling.

| Tab | Who it is for |
|---|---|
| Before match | Drive team: pick the auto, check the alliance, position, controller, cameras and battery |
| Drive | Driver and coach: match clock, alliance, map, whether a camera agrees, alerts |
| Pit check | Pit crew: every drive motor and encoder, loop time, which code is on the robot |
| Testing | Programmers: camera checks, return check, drive to tag, battery graph. The number boxes need `Constants.tuningMode`; press Enter after each one |

Things to know:

- **Alliance** shows red when the alliance is unknown (our code then drives as blue). Station 0 means
  unknown.
- **Position seen by a camera** means at least one camera agrees with the position the robot believes,
  not that both do. It does not mean the robot is on the right starting spot, so compare the map with
  the auto you picked. It also does not promise that X will drive to a tag, which needs a tag in range
  too.
- **Auto the robot has** is the name the robot received. Check it after changing the auto, and again
  after a reconnect or new code.
- **Center_Cam** and **Back_Cam** mean the camera is connected, not that its readings are being used.
- **Match time** shows a red -1 when no match timer is running.
- An empty tile means the robot is not sending that value, or has not measured it yet.

**Change the layout:** edit it in Elastic, save it over the same file, and open a pull request.
`DashboardLayoutTest` checks the file (tiles fit, cameras match the code), and `RobotSimTest` fails if a
tile shows something the simulated robot does not publish. The few topics it can't check are listed in
`DashboardLayout.NOT_IN_THE_SIM_TEST`.

**Use it on another robot:** copy the `elastic` folder and the three test pieces (`DashboardLayout`,
`DashboardLayoutTest`, `checkDashboardTopics` in `RobotSimTest`). A robot on MRT3216-Lib gets most tiles
for free. Then change:

1. the camera tiles, to that robot's cameras in order;
2. the robot size on all three maps;
3. the tiles that only Testy feeds, until that robot logs the same names: `Vision/Confirmation`,
   `Vision/TagMap/Name` and `Auto/ReturnCheck`.

The maps measure from the field center (`coordinate_system` is `center`), as WPILib does since the 2027 beta.
That Elastic 2027.0.0-beta1 picks an auto and draws the maps right with this code was not tried yet.

## Testing vision

Every camera logs under `Vision/Camera<i>` in AdvantageScope: accepted and rejected poses, the
reason for each rejection, std devs, latency and the camera mount. `Vision/Summary` has the totals.

**Cameras.** `VisionConstants.PHOTON_CAMERAS` lists the PhotonVision cameras; add a line for a third
or fourth camera. The name must match the PhotonVision UI exactly.

**Limelight comparison.** Set `LIMELIGHT_ENABLED = true` once it is mounted. It runs **log-only**:
its MegaTag 2 poses go through the same rules and are logged, but never move the robot pose, so
both systems are judged against the same ground truth. The code pushes its mount and the robot
heading to it, so set the mount in `VisionConstants`, not in the Limelight UI.

**Camera mount check.** Put the robot at a measured spot, square to a tag 1.5 to 2 m away. Under
`/Tuning/TransformCheck` set the robot X, Y and heading, the tag ID and the camera index, then press
View. After 2 s, `Vision/TransformCheck/<camera>` shows the solved mount, the CAD mount and the
difference. Accept CAD when it is under 1 cm and 1 degree; otherwise find the cause.

The full tuning procedure (calibration, mount check, measuring the trust values, latency check) is
in the 2027 vision review doc.

**The 2027 field.** Our WPILib version ends at the 2026 field. To load the official 2027 layout, follow
the steps in [`src/main/deploy/apriltags/README.md`](src/main/deploy/apriltags/README.md): copy WPILib's
file there as it is, then set `VisionConstants.OFFICIAL_LAYOUT_FILE`, the expected tag count and field
size, and the fingerprint the build shows. If the file is wrong or was edited later, vision stays off and
a high alert says why.

**Practice tag maps.** On our own practice field, set `VisionConstants.PRACTICE_TAG_MAP` to a map
file in `src/main/deploy/apriltags/` (see the README there), on a practice branch only. If the robot
connects to a real field while a practice map is loaded, vision stops correcting the pose, drive-to-tag
is disabled, and a high
alert says why; `Vision/TagMap/Name` logs which map is in use.

## Before the first drive: confirm these

The step-by-step first-day procedure, with pass/fail checks for each phase, is in
[docs/first-day-test-plan.md](docs/first-day-test-plan.md). Print
[docs/first-day-checklist.md](docs/first-day-checklist.md) to take to the robot.
The CAD lead fills in [docs/cad-export-checklist.md](docs/cad-export-checklist.md) so camera mounts,
mass, module positions and bumper size come from CAD, not guesses.

These were carried over from the 2025 Testy code or are placeholders:

- **Drive motors:** Kraken X60 assumed (`DriveConstants.DRIVE_MOTOR`). Affects sim only.
- **CAN bus:** devices on a CANivore named `Drivetrain` (as in 2025). If the swerve moves to a
  Systemcore CAN port, change `kCANBus` in `TunerConstants` and set `DriveConstants.CAN_FD` to match.
- **Encoder offsets and inverts:** from 2025. Re-run Tuner X if modules were rebuilt.
- **Cameras:** names and mounts are placeholders except Center_Cam's 2025 mount.

## Testing autos

Autos are written in code (`TestAutos`), and their paths are **BLine** files in
`src/main/deploy/autos/paths/`, drawn in the BLine editor from the blue corner. Load them with
`BLinePaths.load("name")`, which turns them into WPILib's field coordinates. They start in the blue
alliance zone, facing away from the driver station. Each path auto resets the robot pose to its
start, so on a practice floor you only need about 3 m x 2 m clear in front of and to the left of the
robot.

| Auto | What it checks |
|---|---|
| Test - Drive Forward (timed, no path) | Drives 1 m/s forward for 2 s. No path, odometry or vision: try it first |
| Test - Drive Forward 2m | 2 m straight on a path. Measure where the robot stops |
| Test - Out and Back (return check) | The same 2 m and back, facing forward. Logs `Auto/ReturnCheck` like the S curve |
| Test - S Curve | The way out of the S curve, once |
| Test - S Curve and Back (return check) | 2 m forward, 1.5 m left, turning to face left while driving, then back. Logs under `Auto/ReturnCheck` how far odometry says it ended from the start |

For a return check, tape the start spot on the floor. `Auto/ReturnCheck/ErrorMeters` is the
path-following error as odometry sees it; the tape-to-robot distance after the run is odometry
drift. Path gains are `PATH_TRANSLATION_KP`, `PATH_ROTATION_KP` and `PATH_CROSS_TRACK_KP` in
`DriveConstants`; speed limits are in `src/main/deploy/autos/config.json` (1 m/s and 2 m/s², gentle enough for
carpet). Translation kP times the speed must stay under the acceleration limit; a unit test checks it. A unit test loads every
path, so a broken path fails the build.

## Running

- **Simulate:** WPILib: Simulate Robot Code. Tick **Sim GUI** when VS Code asks (it is off by
  default, so without the tick no window opens). Open AdvantageScope and connect to the simulator.
  From a terminal, `./gradlew run` starts the simulation without the Sim GUI.
- **Drive the simulator or read a log from the command line:**
  [docs/sim-and-log-tools.md](docs/sim-and-log-tools.md).
- **Replay a log:** set `Constants.simMode = RobotMode.REPLAY` and run `./gradlew run`. It replays the
  log open in AdvantageScope, or asks for the path to a log file if none is open, and saves the
  result next to it with `_sim` added to the name. `./gradlew replayWatch` re-runs replay whenever
  the code changes.
- **Deploy:** WPILib: Deploy Robot Code. Deploying from a branch whose name starts with `event`
  commits your changes automatically first, and is refused while `Constants.tuningMode` is
  `true` (add `-PallowTuningMode` to a command-line deploy to override once).
- **Wrong-robot check:** on the robot, the code compares the Systemcore serial number with
  `Constants.EXPECTED_SERIAL` and raises an alert on a mismatch (it never stops the robot). The
  serial is logged as `RobotSerial` metadata: copy it from the first real log into the constant.
- **Tests:** `./gradlew test`

## License

BSD 3-Clause, see `LICENSE`. Based on the AdvantageKit templates (`AdvantageKit-License.md`);
WPILib terms are in `WPILib-License.md`.
