# Switching Testy to the WPILib 2027 beta

Do this only after Daniel says yes. It takes the robot from WPILib alpha 7 to the 2027.1-1 beta, on the
branch `claude/project-thread-jrnd0r`. `main` stays on alpha 7, so going back is possible. This code has
driven only in simulation, on blue and red. `Main` refuses to start on a real robot until that yes: Claude then
removes the lock, runs the tests again and gives the exact commit to deploy. Checked at the sources on December 25, 2026.

Robot on blocks until step 6. **All parts go together:** a robot with only half of them changed will not run.

| Part | Now | For the beta |
|---|---|---|
| SystemCore image | 14 | 2027.1, newest build |
| WPILib on the laptop | 2027 alpha 7 | 2027.1-1.0-beta |
| Driver Station | FIRST, alpha 7 | FIRST 2027.1.0-beta. The NI Driver Station does not work |
| CANivore package on the SystemCore | for image 14 | `canivore-usb` 1.18 for OS 27.1 |
| Firmware: 8 TalonFX, 4 CANcoder, 1 Pigeon | 26.70 | 27.0.x |
| Firmware: CANivore | see Tuner X | the newest offered. CTRE listed 26.70 as newest; there was no 27 |
| Tuner X | 2026.10 Preview | 2027.0 Preview |
| PhotonVision on the Orange Pis | unknown | **unplugged** for the first drive |

## 1. The day before: download

The laptop needs 64-bit Windows 11.

- [WPILib 2027.1-1.0-beta](https://github.com/wpilibsuite/allwpilib/releases/tag/v2027.1-1.0-beta). It installs next to alpha 7. Keep alpha 7.
- [FIRST Driver Station 2027.1.0-beta](https://github.com/wpilibsuite/FirstDriverStation-Public).
- [The 2027.1 SystemCore image](https://github.com/LimelightVision/systemcore-os-public/releases), the `.llupdate` file. A unit
  without a label is an **alpha** unit; otherwise take the beta file. Take the newest 2027.1 build:
  at least 271 for beta, 440 for alpha.
- **To go back:** from the same page, image 14 for the same kind of unit, both the `.llupdate` and the `.zip`
  (builds 210 for beta and 380 for alpha), and the [Limelight Hardware Manager](https://github.com/wpilibsuite/SystemCoreTesting#tooling).
- [`canivore-usb` 1.18 for Systemcore OS 27.1](https://github.com/wpilibsuite/SystemCoreTesting/blob/main/CTR-Phoenix.md#downloads), and the version for image 14 that is on the robot now.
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
4. Compare every ID, name and license with the photo. The code needs a Pro license for 2027 on the CANivore or
   the devices. The robot reports a missing one on the Driver Station.

## 5. First start, on blocks, disabled

1. In **WPILib 2027 beta** VS Code, on the branch: `./gradlew build`, then WPILib: Deploy Robot Code.
2. **Wait 10 seconds before anyone enables, after every start.** In simulation, Phoenix 27.0.0-beta-1 has the same
   fault as 26.70: a motor whose command changes about 3 seconds after the start can keep its old command.
   **If a motor keeps going when it should have stopped, disable at once.** Restart the code, wait 10 seconds and
   only then enable. Enabling again without a restart can start the motor again.
3. The Driver Station is green, the CANivore's 13 devices answer, and no alert is on except for the unplugged cameras
   and the serial number.
4. Turn each wheel by hand: `Drive/Module0` to `3` follow. Point all wheels straight ahead: the four angles are close to 0.
   If not, stop. Don't change the offsets.
5. Leave it disabled for 5 minutes. No restart, and the loop stays under 20 ms.

## 6. First drive

The field's zero moved: it was the blue corner and is now the center, with X toward the blue wall. A wrong
direction does not show as a build error, so check it by eye. **After every start of the code, point the robot
away from the drivers and press Menu before the first push of the stick.** Without it the stick is right on blue and reversed on red, as on
the old version. Do every row on blocks, then on the floor at low speed.

| Alliance in the Driver Station | Do | Must happen |
|---|---|---|
| Blue | Point the robot away from the driver, press Menu | Heading reads **180** degrees |
| Blue | Left stick forward, then left | Away from the driver, then to the driver's left |
| Blue | Turn the robot 90 degrees, stick forward | Still away from the driver |
| Blue | Sticks released: hold B, let go, then hold A | Wheels in an X, then the heading holds. **B is not a safe stop:** if A or Menu is pressed while B is held, the sticks drive the robot, and still do after A or Menu is let go. To stop it, disable |
| Red | Point the robot away from the driver, press Menu | Heading reads **0** degrees |
| Red | The same stick checks | The same |
| Both | Push the stick, then disable | Stops |

If a wheel keeps turning after the sticks are released, disable. A steering motor that stops answering can cause that for
about half a second in simulation, and B does not stop it. Menu during an auto ends the auto.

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

1. Unplug the Orange Pis. In Tuner X, choose **Custom** as the firmware year, and put 26.70 back on the 13 devices.
2. Put image 14 back with the `.llupdate`. If the web page refuses it, use the `.zip` with the Limelight Hardware
   Manager in flash mode. That erases the SystemCore: set team number 3216 again.
3. Install the old `canivore-usb` package again.
4. `git switch main`, `git submodule update --init --recursive`, and deploy from **WPILib 2027 alpha 7**, with the alpha 7 Driver Station.

Allow 1 to 2 hours (a guess). Decide by the middle of the practice.

## Sources

[WPILib's compatibility table and image steps](https://github.com/wpilibsuite/SystemCoreTesting),
[WPILib's image page](https://docs.wpilib.org/en/latest/docs/zero-to-motion/imaging-your-systemcore.html),
[CTRE's versions](https://github.com/wpilibsuite/SystemCoreTesting/blob/main/CTR-Phoenix.md) and
[changelog](https://api.ctr-electronics.com/changelog). The release pages of the two new image builds could not
be opened from here; that they exist comes from the project's list of versions. Read their notes before installing.
