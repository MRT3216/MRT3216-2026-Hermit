// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.commands.FollowPathCommand;
import com.pathplanner.lib.commands.PathfindingCommand;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.IterativeRobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.Watchdog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.constants.Constants;
import java.lang.reflect.Field;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiConsumer;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/** Robot lifecycle: sets up AdvantageKit logging and runs the command scheduler. */
public class Robot extends LoggedRobot {
    private static final double kLowBatteryVoltage = 11.8;
    private static final double kLowBatteryDisabledSecs = 1.5;
    /**
     * Clears the low-battery alert only once the voltage is back above threshold plus this margin.
     */
    private static final double kLowBatteryHysteresisVolts = 0.5;

    private Command autonomousCommand;
    private final RobotContainer robotContainer;
    private final Timer disabledTimer = new Timer();
    private boolean lowBatteryOn = false;
    private final Alert lowBatteryAlert =
            new Alert(
                    "Battery voltage is very low, turn off the robot or replace the battery to avoid damage.",
                    AlertType.kWarning);

    public Robot() {
        // Record metadata
        Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
        Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
        Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
        Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
        Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
        Logger.recordMetadata(
                "GitDirty",
                switch (BuildConstants.DIRTY) {
                    case 0 -> "All changes committed";
                    case 1 -> "Uncommitted changes";
                    default -> "Unknown";
                });

        // Set up data receivers & replay source
        switch (Constants.getMode()) {
            case REAL:
                // Log to a USB stick ("/U/logs") and publish to NetworkTables
                Logger.addDataReceiver(new WPILOGWriter());
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case SIM:
                Logger.addDataReceiver(new NT4Publisher());
                break;

            case REPLAY:
                setUseTiming(false); // Run as fast as possible
                String logPath = LogFileUtil.findReplayLog();
                Logger.setReplaySource(new WPILOGReader(logPath));
                Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
                break;
        }

        Logger.start();

        // Raise the loop overrun warning threshold
        try {
            Field watchdogField = IterativeRobotBase.class.getDeclaredField("m_watchdog");
            watchdogField.setAccessible(true);
            Watchdog watchdog = (Watchdog) watchdogField.get(this);
            watchdog.setTimeout(Constants.loopPeriodWatchdogSecs);
        } catch (Exception e) {
            DriverStation.reportWarning("Failed to adjust loop overrun warnings.", false);
        }
        CommandScheduler.getInstance().setPeriod(Constants.loopPeriodSecs);

        DriverStation.silenceJoystickConnectionWarning(true);

        // Log active commands
        Map<String, Integer> commandCounts = new HashMap<>();
        BiConsumer<Command, Boolean> logCommandFunction =
                (Command command, Boolean active) -> {
                    String name = command.getName();
                    int count = commandCounts.getOrDefault(name, 0) + (active ? 1 : -1);
                    commandCounts.put(name, count);
                    Logger.recordOutput(
                            "CommandsUnique/" + name + "_" + Integer.toHexString(command.hashCode()), active);
                    Logger.recordOutput("CommandsAll/" + name, count > 0);
                };
        CommandScheduler.getInstance()
                .onCommandInitialize((Command command) -> logCommandFunction.accept(command, true));
        CommandScheduler.getInstance()
                .onCommandFinish((Command command) -> logCommandFunction.accept(command, false));
        CommandScheduler.getInstance()
                .onCommandInterrupt((Command command) -> logCommandFunction.accept(command, false));

        disabledTimer.restart();

        robotContainer = new RobotContainer();

        // Pre-load PathPlanner code while disabled so the first auto path does not overrun the loop.
        CommandScheduler.getInstance()
                .schedule(FollowPathCommand.warmupCommand(), PathfindingCommand.warmupCommand());
    }

    @Override
    public void robotPeriodic() {
        CommandScheduler.getInstance().run();

        double voltage = RobotController.getBatteryVoltage();
        Logger.recordOutput("Battery/Voltage", voltage);
        // The alert is for a battery that has sat disabled, not a sag under load: reset the
        // timer every loop while enabled (the 6328 pattern), and only sample it while disabled.
        if (DriverStation.isEnabled()) {
            disabledTimer.restart();
        }
        if (voltage > 0.0) {
            lowBatteryOn =
                    lowBatteryAlertOn(DriverStation.isEnabled(), voltage, disabledTimer.get(), lowBatteryOn);
            lowBatteryAlert.set(lowBatteryOn);
        }
    }

    /**
     * Whether the low-battery alert should be on: only after the robot has sat disabled at or below
     * {@code kLowBatteryVoltage} for {@code kLowBatteryDisabledSecs}, and stays on until the voltage
     * recovers above the threshold plus {@code kLowBatteryHysteresisVolts}.
     */
    static boolean lowBatteryAlertOn(
            boolean enabled, double voltage, double disabledSecs, boolean currentlyOn) {
        if (enabled || voltage > kLowBatteryVoltage + kLowBatteryHysteresisVolts) {
            return false;
        }
        if (voltage <= kLowBatteryVoltage && disabledSecs >= kLowBatteryDisabledSecs) {
            return true;
        }
        return currentlyOn;
    }

    @Override
    public void disabledInit() {
        disabledTimer.restart();
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {}

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }

    @Override
    public void testPeriodic() {}

    @Override
    public void simulationInit() {}

    @Override
    public void simulationPeriodic() {}
}
