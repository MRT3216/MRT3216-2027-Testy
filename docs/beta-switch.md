# Switching Testy to the WPILib 2027 beta

Daniel said yes on December 30, 2026 to steps 1 to 5: the switch and a **disabled** start. Later that day he said
yes to the first enable **on blocks only**, once everything in step 5 checks out. **The floor waits for his next yes.** It takes the robot from WPILib alpha 7 to the 2027.1-1 beta, on the branch
`claude/project-thread-jrnd0r`. `main` stays on alpha 7. This code has run only in simulation, on blue and red.
Versions checked again on December 30, 2026.

Robot on blocks until step 6. **All parts go together:** a robot with only half of them changed will not run.

| Part | Now | For the beta |
|---|---|---|
| SystemCore image | 2027.0.0-beta17 (a beta unit) | 2027.1 for beta units, build 271 or newer |
| WPILib on the laptop | 2027 alpha 7 | 2027.1-1.1-beta |
| Driver Station | FIRST, alpha 7 | FIRST 2027.1.0-beta. The NI Driver Station does not work |
| CANivore package on the SystemCore | for image 17 | `canivore-usb` 1.18 for OS 27.1 |
| Firmware: 8 TalonFX, 4 CANcoder, 1 Pigeon | 26.1 | 27.0.x |
| Firmware: CANivore | see Tuner X | the newest offered. CTRE listed 26.70 as newest; there was no 27 |
| Tuner X | 2026.10 Preview | 2027.0 Preview |
| PhotonVision on the Orange Pis | unknown | **unplugged** for the first drive |

## 1. The day before: download

The laptop needs 64-bit Windows 11.

- [WPILib 2027.1-1.1-beta](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.1-beta). It installs next to alpha 7. Keep alpha 7.
- [FIRST Driver Station 2027.1.0-beta](https://github.com/wpilibsuite/FirstDriverStation-Public).
- [The 2027.1 SystemCore image](https://github.com/LimelightVision/systemcore-os-public/releases), the `.llupdate` file. Testy has a
  **beta** unit: take the beta file. Take the newest 2027.1 build:
  at least 271.
- **To go back:** from the same page, image 2027.0.0-beta17 (build 233), both the `.llupdate` and the `.zip`, and the [Limelight Hardware Manager](https://github.com/wpilibsuite/SystemCoreTesting#tooling).
- [`canivore-usb` 1.18 for Systemcore OS 27.1](https://github.com/wpilibsuite/SystemCoreTesting/blob/main/CTR-Phoenix.md#downloads), and the version for image 17 that is on the robot now.
- Tuner X Preview, from the same CTRE page.
- The code, once with internet, so everything is on the laptop:

      git fetch
      git switch claude/project-thread-jrnd0r
      git submodule update --init --recursive
      ./gradlew build

## 2. Write down what is on the robot now

- [ ] Photo of the SystemCore's label, and of its web page: image version, team number, network settings, packages.
- [ ] In Tuner X, a photo of the device list: every ID, name, firmware version and license.
- [ ] Check that the drive and steer motors are Kraken X60. The code assumes it (`TunerConstants`). If not, stop and tell Claude.
- [ ] For each of the 13 devices, copy its configs (clipboard icon) into a text file. The code sets the drive,
      steer, CANcoder and Pigeon settings itself at every start; IDs, names and licenses are not in the code.
- [ ] Copy the logs off the robot.

## 3. SystemCore

1. Battery full. Unplug the Orange Pis. Connect by USB.
2. Open <http://robot.local/configure>. At the bottom, select the `.llupdate` and keep everything when it asks.
   It takes a few minutes. **Don't cut the power.**
3. Check the image version, and that the team number is still 3216.
4. **Add Package:** install `canivore-usb` 1.18. Without it the code cannot find the CANivore, so no drive motor answers.
   Restart the robot.

## 4. CTRE firmware

Tuner X cannot always see devices before a robot program runs. If the list is empty, do step 5.1 first, disabled.

1. In Tuner X Preview, open the `Drivetrain` CANivore. 13 devices must show.
2. **CANivore first:** the newest version offered for it.
3. Then choose **2027** as the firmware year and update the 13 devices to 27.0.x. Don't cut the power.
4. Compare every ID, name and license with the photo. A Pro license is not needed. Without one the motors run
   without FOC, so they are weaker, and the Driver Station shows an alert for each.

### New CAN IDs

The code expects these IDs since December 30, 2026. Go by the corner a module is on now. The Pigeon stays 14.

| Corner | Drive | Steer | CANcoder |
|---|---|---|---|
| Back right (first) | 31 | 32 | 33 |
| Front left | 11 | 12 | 13 |
| Front right | 21 | 22 | 23 |
| Back left | 41 | 42 | 43 |

- **Robot code stopped, robot disabled.** Do the back right corner first: its old drive motor was 12, now the front
  left steering motor. With half the IDs changed, the code would steer with a drive motor.
- Blink each device in Tuner X before changing it, and check that the right corner blinks.

## 5. First start, on blocks, disabled

1. In **WPILib 2027 beta** VS Code, on the branch: `./gradlew build`, then WPILib: Deploy Robot Code.
2. **Wait 10 seconds before anyone enables, after every start.** In simulation, Phoenix 27.0.0-beta-1 has the same
   fault as 26.70: a motor whose command changes about 3 seconds after the start can keep its old command.
   **If a motor keeps going when it should have stopped, disable at once.** Restart the code, wait 10 seconds and
   only then enable. Enabling again without a restart can start the motor again.
3. The Driver Station is green, the CANivore's 13 devices answer, and no alert is on except for the unplugged cameras,
   the serial number and missing Pro licenses.
4. Turn each wheel by hand: `Drive/Module0` to `3` follow. Point all wheels straight ahead: the four angles are close to 0.
   If not, stop and send Claude the four numbers. Two modules may have traded corners since the offsets in the code
   were measured, so expect to redo them (`first-day-test-plan.md`, phase 3a). No enable until all four are close to 0.
5. Leave it disabled for 5 minutes. No restart, and the loop stays under 20 ms.

## 6. First drive (on blocks; the floor after Daniel's yes)

The field's zero moved: it was the blue corner and is now the center, with X toward the blue wall. A wrong
direction does not show as a build error, so check it by eye. **After every start of the code, point the robot
away from the drivers and press Menu before the first push of the stick.** The code sets the
heading for the alliance by itself since it took in `main`'s start heading, but only in simulation so far. Do every row on blocks, then on the floor at low speed.

| Alliance in the Driver Station | Do | Must happen |
|---|---|---|
| Blue | Point the robot away from the driver, press Menu | Heading reads **180** degrees |
| Blue | Left stick forward, then left | Away from the driver, then to the driver's left |
| Blue | Turn the robot 90 degrees, stick forward | Still away from the driver |
| Blue | Hold B and push the stick, then also tap A and Menu | Wheels in an X, the robot stays. A and Menu do nothing while B is held |
| Blue | Let go of B, then hold A | The heading holds |
| Red, first enable after a start | Point the robot away from the driver, wait for the alliance, do **not** press Menu, stick forward a little | Away from the driver |
| Red | Point the robot away from the driver, press Menu | Heading reads **0** degrees |
| Red | The same stick checks | The same |
| Both | Push the stick, then disable | Stops |

If a wheel keeps turning after the sticks are released, disable. Menu during an auto ends the auto.

Autos are picked in the dashboard under `Auto Choices`. The 2026 dashboards can't pick one any more: use an Elastic
2027 beta. That it shows the choice was not tried. Before enabling, `/Auto Choices/selected/value` must be the auto you
picked. If the dashboard can't pick, skip the autos. With nothing picked the robot stands still.

After that, the autos, in this order, with 3 m x 2 m free in front of and to the left of the robot. Paths drive at
most 1 m/s. They use BLine, new on this robot. In simulation every one stops within 3 cm of its end and stays there.

1. **Test - Drive Forward (timed, no path)**
2. **Test - Drive Forward 2m**
3. **Test - Out and Back (return check)**
4. **Test - S Curve and Back (return check)**

**Stop and go back** when a wheel turns the wrong way, the robot moves by itself, the code restarts, or a device
drops off the bus twice.

## 7. Cameras, after driving works

There is no PhotonVision release for this beta. The code has the development build
`dev-v2027.0.0-alpha-2-112-g319fc015`. The [development download](https://github.com/PhotonVision/photonvision/releases/tag/Dev)
is replaced with every change, so it is likely a newer one. Export the settings of each Orange Pi, install one,
write down its exact version, and tell Claude **before** the Orange Pi is plugged into the robot. The code
has to move to the same build.

The Limelight's half turn is not checked on a Limelight either. Leave it off.

## 8. Going back

Not tried, and no source promises that it works.

1. Unplug the Orange Pis. Put 26.1 back on the 13 devices, the version they had. `main` needs 26.70, which Tuner X
   does not offer (December 30), so `main` is not known to drive after this until 26.70 is found.
2. **Put the old CAN IDs back** in Tuner X, because `main` still expects them. Robot code stopped, robot disabled, and
   in this order: the front left steering motor must leave 12 before the back right drive motor takes it. Go by the
   corner a module is on now, and blink each device before changing it. The Pigeon stays 14.

   | Corner | Drive | Steer | CANcoder |
   |---|---|---|---|
   | Front left (first) | 3 | 1 | 2 |
   | Front right | 6 | 4 | 5 |
   | Back left | 9 | 7 | 8 |
   | Back right (last) | 12 | 10 | 11 |

   `main` also has the old wheel offsets. If two modules traded corners, it needs the new ones before anyone enables.
3. Put image beta17 back with the `.llupdate`. If the web page refuses it, use the `.zip` with the Limelight Hardware
   Manager in flash mode. That erases the SystemCore: set team number 3216 again.
4. Install the old `canivore-usb` package again.
5. `git switch main`, `git submodule update --init --recursive`, and deploy from **WPILib 2027 alpha 7**, with the alpha 7 Driver Station.

Allow 1 to 2 hours (a guess). Decide by the middle of the practice.

## Sources

[WPILib's compatibility table and image steps](https://github.com/wpilibsuite/SystemCoreTesting),
[WPILib's image page](https://docs.wpilib.org/en/latest/docs/zero-to-motion/imaging-your-systemcore.html),
[CTRE's versions](https://github.com/wpilibsuite/SystemCoreTesting/blob/main/CTR-Phoenix.md) and
[changelog](https://api.ctr-electronics.com/changelog). The release pages of the two new image builds could not
be opened from here; that they exist comes from the project's list of versions. Read their notes before installing.
