# Phoenix start-up check on the real Testy

Finds out whether Testy's own motors can get stuck on an old command after a restart, as they do in
simulation. It is on the branch `claude/project-thread-uxp6he` only. Never merge it. A person deploys it.

The robot stays **disabled** the whole time and no wheel should move. Allow 20 minutes.

## Part 1: is the fault there?

1. Put the robot on blocks with all four wheels off the ground. Close Phoenix Tuner X.
2. Clone this branch into a new folder with its submodule, and deploy it from there.
3. In AdvantageScope, connect to the robot and open `/StartupCheck/Status`. It says in plain words what is
   going on. The Driver Station console may show the same line.
4. Do **not** enable. If someone does, that start stops itself and says so.
5. Wait about 15 minutes, until the status starts with `DONE` (40 starts of each kind).
6. Deploy Testy's normal code from its normal folder before you do anything else.

| Status starts with | What it means |
| --- | --- |
| `DONE: FAULT FOUND, AND THE FIX STOPS IT` | The fault is real on Testy and the fix works. |
| `DONE: FAULT NOT SEEN` | The fault is unlikely on Testy: under about 1 start in 13. In simulation 21 of 24 normal starts were stuck. It is not proof that it can't happen. |
| `DONE: THE FIX DID NOT WORK` | Keep the two safety rules and tell Daniel. |
| `NO ANSWER` | The check can't read the motors, or real motors don't say what they follow while disabled. It proves nothing either way. |

Every start is also listed in `/home/systemcore/phoenix-startup-check.csv` on the robot.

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
