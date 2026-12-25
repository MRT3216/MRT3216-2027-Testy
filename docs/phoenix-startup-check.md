# Phoenix start-up check on the real Testy

Finds out whether Testy's own motors can get stuck on an old command after a restart, as they do in
simulation. It is on the branch `claude/project-thread-uxp6he` only. Never merge it. A person deploys it.

The robot stays **disabled** the whole time and no wheel should move. Allow 20 minutes.

## Part 1: is the fault there?

1. Put the robot on blocks with all four wheels off the ground, battery above 12.3 V. One person stays
   at the Driver Station with a hand on Enter (disable). Close Phoenix Tuner X.
2. Check out this branch, run `git submodule update --init --recursive`, then WPILib: Deploy.
3. Open the console. A line like this comes about every 10 seconds, and "robot code" goes on and off:
   `normal: ok; 610 switches. So far: normal 0 of 1 starts stuck, fix 0 of 0, no result 0 and 0`
4. Do **not** enable. If someone does, that start stops itself and says so.
5. Leave it for 15 minutes, until it has counted about 40 normal and 40 fix starts. Write down the last
   line, and the time of any `stuck` line. Take a photo of the console.
6. Redeploy Testy's normal code (`main`) before you do anything else.

| Result | What it means |
| --- | --- |
| Any normal start `stuck`, no fix start | The fault is real on Testy and the fix works. |
| No stuck start in 40 of each | The fault is unlikely on Testy: under about 1 start in 13. In simulation 21 of 24 normal starts were stuck. It is not proof that it can't happen. |
| Any fix start `stuck` | The fix does not work on the real robot. Keep the two safety rules and tell Daniel. |
| `no answer from ... motors` or `no result` every time | The check can't reach the motors. It proves nothing; send the console text. |

It is not known whether a real motor tells its control type while disabled, as a simulated one does. If
`switches` is 0, or every motor is stuck from the first second, this check does not work on the real
robot, and says nothing about the fault.

## Part 2: does Testy still drive well with the fix?

Do this once Testy's `lib` has the fix (`OneShotTalonFX`), still on blocks, before driving on the floor.

1. Enable teleop. Drive all four wheels forward, back and turning for one minute. **Pass:** smooth, with
   no short cuts in power. A motor now stops by itself if the robot code stalls for more than 0.1 s.
2. In the log, look at the longest `RealOutputs/LoggedRobot/FullCycleMS` while enabled. **Pass:** under
   100 ms.
3. Hold X. **Pass:** the wheels hold their X for 10 seconds. A hand can't easily turn one.
4. Disable while the wheels spin. **Pass:** they stop at once, and stay stopped after enabling again with
   the sticks released.
5. Restart the code five times. Each time enable as soon as the Driver Station allows it and drive
   gently. **Pass:** every wheel follows the sticks. This one breaks the 10-second rule on purpose, so keep
   the robot on blocks and a hand on Enter.
