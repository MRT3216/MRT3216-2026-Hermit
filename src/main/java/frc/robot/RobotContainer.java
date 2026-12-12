package frc.robot;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.constants.Constants.OperatorConstants;
import frc.robot.subsystems.drive.Drive;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;
import yams.mechanisms.swerve.utility.SwerveInputStream;

/** Declares Hermit's subsystems, driver bindings and autonomous chooser. */
public class RobotContainer {
    private final CommandXboxController driver =
            new CommandXboxController(OperatorConstants.kDriverControllerPort);

    private final Drive drive;

    private final LoggedDashboardChooser<Command> autoChooser;

    public RobotContainer() {
        // Register named commands before building any PathPlanner autos.
        NamedCommands.registerCommand("test", Commands.print("Hermit named command works"));

        drive = new Drive();

        // buildAutoChooser() throws if PathPlanner failed to configure (missing settings.json).
        SendableChooser<Command> chooser =
                AutoBuilder.isConfigured()
                        ? AutoBuilder.buildAutoChooser()
                        : new SendableChooser<Command>();
        autoChooser = new LoggedDashboardChooser<>("Auto Choices", chooser);

        configureBindings();
    }

    private void configureBindings() {
        // Left stick translates (alliance-relative), right stick X turns.
        SwerveInputStream driveInput =
                drive
                        .inputStream(
                                () -> -driver.getLeftY(), () -> -driver.getLeftX(), () -> -driver.getRightX())
                        .deadband(OperatorConstants.kDeadband)
                        .withScaleTranslation(OperatorConstants.kTranslationScale)
                        .withAllianceRelativeControl();

        drive.setDefaultCommand(drive.driveFieldOriented(driveInput));

        // Start: reset heading so the robot's front faces away from the driver station
        driver.start().onTrue(drive.zeroHeading());
        // Left bumper (hold): lock wheels in an X
        driver.leftBumper().whileTrue(drive.lock());
    }

    public Command getAutonomousCommand() {
        return autoChooser.get();
    }
}
