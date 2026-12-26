# Commands v3 notes

How Commands v2 code becomes v3 code, and what goes wrong. What else changed with the WPILib beta, and what `main` waits
for, is in `lib/docs/wpilib-beta.md`.

## How v2 maps to v3

| v2 | v3 |
| --- | --- |
| `extends SubsystemBase`, `periodic()` | `implements Mechanism`, and `Scheduler.getDefault().addPeriodic(this::periodic)` in the constructor |
| `Commands.run(action, drive)` | `drive.runRepeatedly(action).named("...")` (a name is required) |
| `Commands.sequence(...)` with timers and shared state | one coroutine: `drive.run(co -> { ...; co.yield(); })` |
| `Commands.defer`, `deferredProxy` | read the value at the top of the coroutine, then `co.await(command)` |
| `.finallyDo(...)` | code at the end of the coroutine **and** `.whenCanceled(...)` |
| `.ignoringDisable(true)` | a command that requires no mechanism. Any other command is refused or cancelled while disabled |
| a `Command` subclass (`DriveToPose`) | `implements Command`, with the old life cycle written out in `run` |
| `org.wpilib.command2.sysid.SysIdRoutine` | `org.wpilib.command3.sysid.SysIdRoutine` |

## Traps

- **`finally` does not run when a command is cancelled.** Java's `try`/`finally` around a `yield` is skipped, so a motor
  stop placed there never happens. Use `whenCanceled` for a cancel, or `whenExited` for both endings.
- **A loop without `co.yield()` freezes the whole robot program.**
- **Mechanisms cannot be unregistered**, so unit tests in one JVM keep polling the mechanisms of earlier tests.
- **BLine has no motion profile.** It brakes at `kP * speed`, so that must stay under the path's acceleration limit. With
  its documented kP of 5 and our 2 m/s² limit, the robot overshot by 0.65 m in simulation.

## Not updated yet

`docs/first-day-test-plan.md`, `docs/first-day-checklist.md`, `docs/cad-export-checklist.md`, `docs/PLAN.md` and
`AGENTS.md` still describe alpha 7 and PathPlanner. Rewrite them when this branch is ready for `main`.
