# MRT3216 2026 Hermit

Robot code for **Hermit**, MRT3216's swerve test robot, rebuilt on WPILib 2026 for the roboRIO.

Hermit is a drive base only: four swerve modules with SparkMax + NEO drive and steer motors,
CANcoders, and a navX on USB. It has no camera. It does not use the 2027 MRT3216-Lib; it stays self-contained.

## Build season status

Hermit keeps moving forward through build season; the next practice is Dec 29 (Daniel, Dec 18).
Changes are checked on the robot at practice before they count as done. YAGSL and YAMS stay at
2026.10.03 (see below), and module offsets and PID change only from measurements taken on the
robot. Open work: #25 (weighing and drive characterization at the robot), the navX-drop heading
fallback (PR 62), the Dec 9 audit issues (#58 to #61) and, after kickoff, #15.

## Versions

| Library | Version | Notes |
| --- | --- | --- |
| WPILib / GradleRIO | 2026.2.1 | Latest 2026 GradleRIO release. Java 17. |
| YAGSL | 2026.10.03 | **Pinned.** Last YAGSL for WPILib 2026. 2026.10.08 and later target WPILib 2027 / SystemCore only. |
| YAMS | 2026.10.03 | **Pinned.** The version YAGSL 2026.10.03 is built against. YAMS 2026.10.13 changed `SwerveDriveConfig.withGyro` and breaks YAGSL 2026.10.03 at runtime. |
| AdvantageKit | 26.0.2 | Same as 2026 Rebuilt. |
| PathPlannerLib | 2026.1.2 | |
| REVLib | 2026.0.5 | SparkMax. |
| Phoenix 6 | 26.3.0 | CANcoders only. |
| Studica | 2026.0.0 | navX (`com.studica.frc.AHRS`). |
| Phoenix 5, ThriftyLib | 5.36.0, 2026.1.2 | Not used by Hermit, but YAGSL's vendordep requires them and GradleRIO refuses to build without them. |

### Do not update YAGSL or YAMS

Do not run "Check for updates" on the YAGSL or YAMS vendordeps. Their latest versions are built for
WPILib 2027 and will not build or run here. The vendordep files in this repo point at the pinned
2026.10.03 JSON files so the online updater has nothing newer to offer, but double-check before
accepting any YAGSL or YAMS update.

## Layout

```
src/main/java/frc/robot
├── Robot.java              AdvantageKit logging setup, command scheduler
├── RobotContainer.java     Subsystems, driver bindings, auto chooser
├── constants/              Constants (speeds, PID, controller), FieldConstants
├── subsystems/drive/       Drive: YAGSL/YAMS swerve + navX + PathPlanner AutoBuilder
└── util/                   AllianceFlipUtil, LocalADStarAK, LoggedTunableNumber
src/main/deploy
├── swerve/hermit/          YAGSL JSON: module CAN IDs, offsets, gearing, PID
└── pathplanner/            PathPlanner settings, paths and autos
```

The structure follows the 2026 Rebuilt repo. One difference: YAGSL owns the motor controllers, so the
drive does not use AdvantageKit's IO-layer pattern. Drive state is logged as AdvantageKit outputs
(visible in AdvantageScope) but the drive does not replay.

## Driver controls (Xbox, port 0)

| Input | Action |
| --- | --- |
| Left stick | Drive, field-relative and alliance-relative |
| Right stick X | Turn |
| Start | Reset heading: the robot's current front faces away from your driver station |
| Left bumper (hold) | Lock wheels in an X |

## First time on the robot

These carried over from the 2025 code and need checking, because YAGSL 2026 is built on YAMS and
may interpret them differently:

1. **Module offsets.** With the robot on blocks, enable and push forward slowly. All four wheels
   should point straight and spin forward. If a wheel points sideways or backward, re-measure its
   `absoluteEncoderOffset` in `swerve/hermit/modules/*.json`.
2. **Inversions.** Drive and steer are marked inverted on all modules, as in 2025. If a module fights
   the others, flip its `inverted.drive` or `inverted.angle`.
3. **navX direction.** Turn the robot left by hand: `Drive/GyroYawDeg` in AdvantageScope should go up.
4. **PID.** `pidfproperties.json` holds starting values only (drive kV is computed from the NEO free
   speed). Tune with YAMS live tuning (`Mechanisms/Drive/tuning` on the dashboard).

## Build and deploy

```
./gradlew build      # compile, check formatting (Spotless) and run unit tests
./gradlew spotlessApply  # fix formatting when the build reports a Spotless failure
./gradlew deploy     # deploy to the roboRIO (team 3216)
./gradlew simulateJava
```

CI runs `./gradlew build` on every push and pull request.
