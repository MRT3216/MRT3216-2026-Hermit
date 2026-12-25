package frc.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Degrees;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.pathfinding.Pathfinding;
import com.pathplanner.lib.util.PathPlannerLogging;
import com.studica.frc.AHRS;
import com.studica.frc.AHRS.NavXComType;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.constants.Constants;
import frc.robot.constants.Constants.DriveConstants;
import frc.robot.util.AllianceFlipUtil;
import frc.robot.util.LocalADStarAK;
import java.io.File;
import java.util.function.DoubleSupplier;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;
import swervelib.parser.SwerveParser;
import yams.mechanisms.config.SwerveDriveConfig;
import yams.mechanisms.swerve.SwerveDrive;
import yams.mechanisms.swerve.utility.SwerveInputStream;

/**
 * Hermit's swerve drive: four SparkMax + NEO modules with CANcoders and a navX on USB.
 *
 * <p>YAGSL reads the JSON files in {@code src/main/deploy/swerve/hermit} and builds a YAMS {@link
 * SwerveDrive}. YAGSL owns the motor controllers, so this subsystem does not use AdvantageKit's IO
 * layer pattern. It logs drive state as AdvantageKit outputs instead, which show up in
 * AdvantageScope but do not replay.
 *
 * <p>YAGSL 2026.10.03 only knows the navX3 on CAN, so the swervedrive.json gyro type is {@code
 * custom} and the navX is created here.
 */
public class Drive extends SubsystemBase {
    private final AHRS navx = new AHRS(NavXComType.kUSB1);
    private final SwerveDrive drive;
    private final HeadingSource heading;

    /** Stands in for the navX's reading count in simulation. */
    private int simReadings = 1;

    private final Alert wheelHeadingAlert =
            new Alert(
                    "Heading comes from the wheels and will drift: the navX is unplugged, calibrating or just"
                            + " came back.",
                    AlertType.kError);

    public Drive() {
        // Before the swerve drive, which reads the gyro while it is built. In simulation there is no
        // navX, so it counts as usable and nothing changes there.
        heading =
                new HeadingSource(
                        () -> !RobotBase.isReal() || (navx.isConnected() && !navx.isCalibrating()),
                        this::navxUpdateCount,
                        // navX yaw is clockwise-positive; WPILib expects counter-clockwise-positive.
                        () -> Rotation2d.fromDegrees(-navx.getAngle()),
                        this::kinematics,
                        this::modulePositions,
                        Timer.getFPGATimestamp());
        SwerveDriveConfig config = swerveConfig(heading).withSubsystem(this);

        SwerveParser.parse(new File(Filesystem.getDeployDirectory(), DriveConstants.kSwerveConfigDir));
        drive = SwerveParser.createSwerveDrive(config);
        heading.startWheels();

        configurePathPlanner();
    }

    /**
     * The swerve library's settings, all but the subsystem. On a real robot the library reads the
     * heading live for odometry and field-relative driving; in simulation it uses its own simulated
     * gyro instead.
     */
    static SwerveDriveConfig swerveConfig(HeadingSource heading) {
        return new SwerveDriveConfig()
                .withGyro(heading::gyroAngle)
                .withStartingPose(Pose2d.kZero)
                .withMaximumChassisSpeed(DriveConstants.kMaxLinearSpeed, DriveConstants.kMaxAngularSpeed)
                .withTranslationController(new PIDController(DriveConstants.kTranslationP, 0, 0))
                .withRotationController(new PIDController(DriveConstants.kRotationP, 0, 0))
                .withTelemetry("Drive", Constants.telemetryVerbosity());
    }

    private void configurePathPlanner() {
        RobotConfig ppConfig;
        try {
            ppConfig = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            DriverStation.reportError(
                    "Failed to load PathPlanner settings: " + e.getMessage(), e.getStackTrace());
            return;
        }

        AutoBuilder.configure(
                this::getPose,
                this::resetOdometry,
                drive::getRobotRelativeSpeed,
                (speeds, feedforwards) ->
                        drive.setRobotRelativeChassisSpeeds(speeds, feedforwards.linearForces()),
                new PPHolonomicDriveController(
                        new PIDConstants(DriveConstants.kPathTranslationP, 0.0, 0.0),
                        new PIDConstants(DriveConstants.kPathRotationP, 0.0, 0.0)),
                ppConfig,
                AllianceFlipUtil::shouldFlip,
                this);

        Pathfinding.setPathfinder(new LocalADStarAK());
        PathPlannerLogging.setLogActivePathCallback(
                path -> Logger.recordOutput("Odometry/Trajectory", path.toArray(new Pose2d[0])));
        PathPlannerLogging.setLogTargetPoseCallback(
                target -> Logger.recordOutput("Odometry/TrajectorySetpoint", target));
    }

    @Override
    public void periodic() {
        simReadings++;
        heading.update(Timer.getFPGATimestamp());
        drive.updateTelemetry();

        wheelHeadingAlert.set(!heading.usingGyro());
        Logger.recordOutput("Drive/HeadingSource", heading.usingGyro() ? "navX" : "Wheels");

        Logger.recordOutput("Odometry/Robot", getPose());
        Logger.recordOutput("Drive/ModuleStates", drive.getModuleStates());
        Logger.recordOutput("Drive/ModuleStatesSetpoint", drive.getDesiredModuleStates());
        Logger.recordOutput("Drive/ChassisSpeeds", drive.getRobotRelativeSpeed());
        Logger.recordOutput("Drive/ChassisSpeedsSetpoint", drive.getDesiredChassisSpeeds());
        Logger.recordOutput("Drive/GyroYawDeg", drive.getGyroAngle().in(Degrees));
        Logger.recordOutput("Drive/NavXConnected", navx.isConnected());
    }

    /** In simulation every loop has a new reading. */
    private double navxUpdateCount() {
        return RobotBase.isReal() ? navx.getUpdateCount() : simReadings;
    }

    private SwerveDriveKinematics kinematics() {
        return drive.getKinematics();
    }

    private SwerveModulePosition[] modulePositions() {
        return drive.getModulePositions();
    }

    @Override
    public void simulationPeriodic() {
        drive.simIterate();
        Logger.recordOutput("Odometry/SimPose", drive.getSimPose());
    }

    /** Field-relative pose from odometry. */
    public Pose2d getPose() {
        return drive.getPose();
    }

    /** Ground-truth pose in simulation (commanded speeds integrated perfectly). */
    public Pose2d getSimPose() {
        return drive.getSimPose();
    }

    public void resetOdometry(Pose2d pose) {
        drive.resetOdometry(pose);
    }

    /**
     * Joystick input stream. Translation is alliance-relative, so pushing forward always drives away
     * from your own driver station.
     */
    public SwerveInputStream inputStream(DoubleSupplier x, DoubleSupplier y, DoubleSupplier rot) {
        return new SwerveInputStream(drive, x, y, rot);
    }

    /** Drive with field-relative speeds, using the pose estimator's heading. */
    public Command driveFieldOriented(Supplier<ChassisSpeeds> fieldRelativeSpeeds) {
        return run(() ->
                        drive.setRobotRelativeChassisSpeeds(
                                ChassisSpeeds.fromFieldRelativeSpeeds(
                                        fieldRelativeSpeeds.get(), getPose().getRotation())))
                .withName("DriveFieldOriented");
    }

    /** Point the wheels in an X so the robot is hard to push. */
    public Command lock() {
        return run(drive::lockPose).withName("Lock");
    }

    /**
     * Reset the heading so the robot's current front faces away from our driver station. Keeps the
     * current field position.
     */
    public Command zeroHeading() {
        return runOnce(
                        () ->
                                resetOdometry(
                                        new Pose2d(
                                                getPose().getTranslation(), AllianceFlipUtil.apply(Rotation2d.kZero))))
                .ignoringDisable(true)
                .withName("ZeroHeading");
    }

    /** Drive to a field pose with YAMS's built-in PID controller. */
    public Command driveToPose(Pose2d pose) {
        return drive.driveToPose(pose).withName("DriveToPose");
    }
}
