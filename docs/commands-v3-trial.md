# Commands v3 trial (simulation only)

This branch is Testy and MRT3216-Lib on WPILib Commands v3, with one BLine auto instead of PathPlanner. It is an
experiment, not a merge candidate, and `Main` refuses to start on a real robot: on alpha 7, v3 commands keep running while
the robot is disabled ([allwpilib#9481](https://github.com/wpilibsuite/allwpilib/issues/9481), fixed in alpha 8).

## How v2 maps to v3

| v2 | v3 in this branch |
| --- | --- |
| `extends SubsystemBase`, `periodic()` | `implements Mechanism`, and `Scheduler.getDefault().addPeriodic(this::periodic)` in the constructor |
| `Commands.run(action, drive)` | `drive.runRepeatedly(action).named("...")` (a name is required) |
| `Commands.sequence(...)` with timers and shared state | one coroutine: `drive.run(co -> { ...; co.yield(); })` |
| `Commands.defer`, `deferredProxy` | read the value at the top of the coroutine, then `co.await(command)` |
| `.finallyDo(...)` | code at the end of the coroutine **and** `.whenCanceled(...)` |
| `.ignoringDisable(true)` | none in alpha 7; from alpha 8, a command that requires no mechanism, or `controllableDuringDisabled()` |
| a `Command` subclass (`DriveToPose`) | `implements Command`, with the old life cycle written out in `run` |
| `SysIdRoutine` | not in alpha 7; added in alpha 8 |

## Traps

- **`finally` does not run when a command is cancelled.** Java's `try`/`finally` around a `yield` is skipped, so a motor
  stop placed there never happens. Use `whenCanceled` (alpha 8 adds `onExit`, which covers both endings).
- **A loop without `co.yield()` freezes the whole robot program.**
- **Mechanisms cannot be unregistered**, so unit tests in one JVM keep polling the mechanisms of earlier tests.
- **BLine has no motion profile.** It brakes at `kP * speed`, so that must stay under the path's acceleration limit. With
  its documented kP of 5 and our 2 m/s² limit, the robot overshot by 0.65 m in simulation.

## Trial-only code

`disabledInit` and `disabledExit` in Lib's `MrtRobot`, and `stoppedWhileDisabled` in `SwerveDrive`, stand in for the alpha 8
fix. Remove them when moving to alpha 8 or later. `PathplannerLib` stays only for `SwerveConfig`'s settings classes.
