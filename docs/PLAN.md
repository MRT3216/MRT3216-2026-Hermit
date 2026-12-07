# Hermit (2026 robot code): plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, and the swerve JSON). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes, per the test command in `AGENTS.md`.

## Phases

1. [ ] **Phase 1.** Set UTF-8 source encoding in build.gradle. build.gradle is an owner-reviewed path, so Dan reviews the merge. Hermit issue 14 removes the non-ASCII characters; this stops the same break coming back. Touches: build.gradle only. **Agent:** Claude. **Tier:** high-risk.
2. [ ] **Phase 2.** Guard drive startup and read the gyro once per loop. Drive.java:67-68 parses the swerve JSON with no guard, so a bad deploy file fails at startup. Drive.java:106 and :114 call navx.isConnected() twice per loop. Drive is a high-risk path: this runs interactively with Dan, not through dispatch. Touches: src/main/java/frc/robot/subsystems/drive/Drive.java, src/test/java/frc/robot/subsystems/drive/. **Agent:** Claude (interactive). **Tier:** high-risk.
3. [ ] **Phase 3.** Replace the reflection on IterativeRobotBase.m_watchdog. Robot.java near line 74 (line number not re-checked) reads a private WPILib field by reflection, which can break on a WPILib update. Robot.java is a high-risk path. Touches: src/main/java/frc/robot/Robot.java. **Agent:** Claude (interactive). **Tier:** high-risk.

Not phases yet: moving the duplicate utils onto MRT3216-Lib waits for Dan's answer on issue 15, so it is not listed where dispatch would pick it up.

Phases are ordered by priority and touch separate files, so phases 1 and 2 can run in parallel unless a phase says it depends on another. A high-risk phase is never dispatched: it runs interactively with Dan.

## Phase 1

**Tier:** high-risk. Touches: build.gradle only.

Steps:
1. Add options.encoding = 'UTF-8' for the Java compile tasks.
2. Check with LC_ALL=C ./gradlew build.

Acceptance:
- ./gradlew build passes in a C locale and in CI.
- No other line in build.gradle changes.

## Phase 2

**Tier:** high-risk. Touches: src/main/java/frc/robot/subsystems/drive/Drive.java, src/test/java/frc/robot/subsystems/drive/.

Steps:
1. Write a test that pins the current startup and gyro behavior first.
2. Catch the parse failure, report it through DriverStation and log it, then stop with a clear message.
3. Read isConnected() once per loop into a local.

Acceptance:
- ./gradlew build passes.
- The new test fails on the old code and passes on the new.
- Dan reviews the diff.

## Phase 3

**Tier:** high-risk. Touches: src/main/java/frc/robot/Robot.java.

Steps:
1. Re-read the code and confirm what the reflection is for.
2. Pick the public API that gives the same result, or wrap the reflection so a failure logs and continues.

Acceptance:
- ./gradlew build passes.
- Robot start-up in simulation still runs.
- Dan reviews the diff.


