# Hermit (2026 robot code): plan

The work queue for agents in this repo. `/dispatch` picks up work from two places:

- **Phases** listed below. Each one is a phase-list line with a tier, for example:
  `1. [ ] **Phase N.** Short title. What to do, and the files it touches. **Agent:** Codex / Claude. **Tier:** standard.`
  Put the phase's steps in a `## Phase N` section under the list. Tick the box when the phase is done.
- **GitHub issues** labelled `ready` that have a `Tier:` line. Use these for single fixes and small changes. Use a phase here for multi-step work.

Tiers: **light** (docs, small mechanical edits), **standard** (normal code), **high-risk** (drive control, motor output and current limits, and the swerve JSON). High-risk work runs interactively with Dan and is never dispatched. A phase is done when `npm test` passes (`./gradlew build` for compile, Spotless check and unit tests, plus the shared-rules drift check, per `AGENTS.md`).

## Phases

The order agreed Dec 8: bring-up, characterization, starter autos, robustness.

1. [ ] **Phase 1.** Bring-up. Confirm the robot drives on the current YAGSL config after the off-season changes. Files: `src/main/deploy/swerve/` (owner-reviewed, stops for Dan). **Agent:** interactive with Dan. **Tier:** high-risk.
2. [ ] **Phase 2.** Characterization. Wheel radius and drive feedforward; drive kV and kS are 0 (issue #25). Runs on the robot. Files: drive constants, logs. **Agent:** interactive with Dan. **Tier:** high-risk.
3. [x] **Phase 3.** Starter autos. Forward 2 m, out and back, S curve and back in the PathPlanner "Testing" folder, plus a test that builds `RobotContainer` in simulation and a test that every `.auto` references existing paths. Done with issue #27. Files: `src/main/deploy/pathplanner/`, `src/test/java/frc/robot/`. **Agent:** Codex / Claude. **Tier:** standard.
4. [ ] **Phase 4.** Robustness. Low-battery alert (issue #26, done in PR 29) and PathPlanner mass and Spotless (issue #28, done in PR 31) are closed; the remainder is Lib-duplicate utils (issue #15). **Agent:** Codex / Claude. **Tier:** standard.

## Phase 1

- Drive the robot on blocks, then on the floor; confirm module directions, encoder zeros and heading.
- Every touched file under `src/main/deploy/swerve/` is owner-reviewed and stops for Dan.

## Phase 2

- Run the wheel-radius and feedforward characterization and record the results.
- Put the measured kS, kV and wheel radius into the drive constants (owner-reviewed).

## Phase 3

- Done: the "Testing" folder holds `Forward 2m`, `Back 2m`, `S Curve`, `S Curve Return` and the autos `Test - Drive Forward 2m`, `Test - Out and Back`, `Test - S Curve`, `Test - S Curve and Back`.
- `RobotContainerTest` builds the robot in simulation; `AutoPathsTest` checks every `.auto` references paths that exist.

## Phase 4

- Issues #26 (PR 29) and #28 (PR 31) are done; the remainder is #15 (Lib-duplicate utils).
