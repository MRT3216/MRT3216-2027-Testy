# Trial: wpilib-simulator and wpilog2json (issue 104)

Scratch branch, simulation only, not for `main`. Neither tool is added to the project.

- `Robot.java` writes a log file in simulation when `TRIAL_LOG` is set. `main` writes no file in simulation.
- `drive.sh <robot dir> <wpilib-simulator dist/cli.mjs> <log.wpilog>` starts the simulated robot, drives forward for
  about 3 seconds, runs autonomous for about 6 seconds, then stops it. It needs Node 22 and JDK 25.
- wpilib-simulator 1.0.1 hangs on alpha 7. In `dist/src-*.mjs`, `#handleMessage` picks the WPILib version only from a
  Driver Station message that has `>autonomous`, which alpha 7 never sends. Changing it to choose 2027 when
  `>robotMode` is present fixes it. Alpha 8 and 2027.1-1.0-beta send both, so the npm version should work unchanged
  (run on the beta; alpha 8 only read in WPILib's source).
- wpilog2json 0.14.0 was built from source at commit 730a036. Example, where did the robot go:
  `wpilog2json read run.wpilog -e '*/SimTruePose' --every 1`
