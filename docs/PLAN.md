# Testy (2027 robot code): plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, and odometry or vision pose fusion). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes (`./gradlew build` for compile and unit tests, plus the shared-rules drift check, per `AGENTS.md`).

## Phases

1. [x] **Phase 1.** Headless sim test for the required log keys (issue #25). Run the robot loop in sim and assert the audit's required AdvantageKit keys reach the log, so a logging gap like MRT3216-Lib L1 cannot pass CI again. Done: `src/test/java/frc/robot/RobotSimTest.java` (PR 34, fixes #25). Files: a new test under `src/test/`; `build.gradle` only if the test needs a new task (then it stops for Dan). **Agent:** Codex / Claude. **Tier:** standard.
2. [x] **Phase 2.** X button: latch the pressed tag, cap DriveToPose speed, scale the teleop turn rate (issue #27). Done: PR 67. Files: `RobotContainer.java`, `constants/DriveConstants.java` (owner-reviewed, stops for Dan). **Agent:** interactive with Dan. **Tier:** high-risk.
3. [ ] **Phase 3.** First SystemCore day: confirm the placeholder constants (issue #28). Files: `constants/DriveConstants.java`, `constants/VisionConstants.java`, `TunerConstants.java`, `src/main/deploy/pathplanner/settings.json` (all owner-reviewed). **Agent:** interactive with Dan on the first hardware day. **Tier:** standard.

## Phase 1

- Write a headless test that builds `RobotContainer`, runs the robot loop in sim (enabled), and captures the AdvantageKit log.
- Assert the audit's required keys (drive pose, module states, chassis velocities, vision summaries) appear.
- Owner review if `build.gradle` needs a new task.

## Phase 2

- Latch the target tag when the X button is pressed instead of re-finding the nearest tag every loop.
- Check the spot in front of the tag is reachable and cap the DriveToPose speed.
- Scale the teleop turn rate so full stick is not top speed divided by module radius.
- High-risk: run interactively with Dan; `DriveConstants.java` stops for him.

## Phase 3

- Work the checklist in issue #28 on the first hardware day: motor types, mass with bumpers and battery, moment of inertia (also in `pathplanner/settings.json`), camera names and mounts.
- Every touched file is owner-reviewed; Dan confirms each value.

