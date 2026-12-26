// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.pathplanner.lib.commands.FollowPathCommand;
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
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;

/** Robot lifecycle: sets up AdvantageKit logging and runs the command scheduler. */
public class Robot extends LoggedRobot {
    private static final double kLowBatteryVoltage = 11.8;
    private static final double kLowBatteryDisabledSecs = 1.5;

    private Command autonomousCommand;
    private final RobotContainer robotContainer;
    private final Timer disabledTimer = new Timer();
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

        // On the robot, also log to a USB stick ("/U/logs").
        if (isReal()) {
            Logger.addDataReceiver(new WPILOGWriter());
        }
        Logger.addDataReceiver(new NT4Publisher());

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
        CommandScheduler.getInstance()
                .onCommandInitialize(
                        command -> Logger.recordOutput("CommandsAll/" + command.getName(), true));
        CommandScheduler.getInstance()
                .onCommandFinish(command -> Logger.recordOutput("CommandsAll/" + command.getName(), false));
        CommandScheduler.getInstance()
                .onCommandInterrupt(
                        command -> Logger.recordOutput("CommandsAll/" + command.getName(), false));

        disabledTimer.restart();

        robotContainer = new RobotContainer();

        // Pre-load PathPlanner code while disabled so the first auto path does not overrun the loop.
        CommandScheduler.getInstance().schedule(FollowPathCommand.warmupCommand());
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
            lowBatteryAlert.set(
                    lowBatteryAlertOn(DriverStation.isEnabled(), voltage, disabledTimer.get()));
        }
    }

    /** Only a battery that has sat disabled counts, not a sag while driving. */
    static boolean lowBatteryAlertOn(boolean enabled, double voltage, double disabledSecs) {
        return !enabled && voltage <= kLowBatteryVoltage && disabledSecs >= kLowBatteryDisabledSecs;
    }

    @Override
    public void disabledInit() {
        disabledTimer.restart();
    }

    @Override
    public void autonomousInit() {
        autonomousCommand = robotContainer.getAutonomousCommand();
        if (autonomousCommand != null) {
            CommandScheduler.getInstance().schedule(autonomousCommand);
        }
    }

    @Override
    public void teleopInit() {
        if (autonomousCommand != null) {
            autonomousCommand.cancel();
        }
    }

    @Override
    public void testInit() {
        CommandScheduler.getInstance().cancelAll();
    }
}
