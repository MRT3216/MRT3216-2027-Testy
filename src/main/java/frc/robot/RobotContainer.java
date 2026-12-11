// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import frc.robot.auto.TestAutos;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.TeleopTuning;
import frc.robot.constants.VisionConstants;
import java.util.List;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.auto.AutoSetup;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.drive.DriveCommands;
import org.mrt3216.lib.drive.GyroIO;
import org.mrt3216.lib.drive.GyroIOPigeon2;
import org.mrt3216.lib.drive.ModuleIO;
import org.mrt3216.lib.drive.ModuleIOSim;
import org.mrt3216.lib.drive.ModuleIOTalonFX;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.robot.RobotBody;
import org.mrt3216.lib.robot.RobotMode;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionIOLimelight;
import org.mrt3216.lib.vision.VisionIOPhotonVision;
import org.mrt3216.lib.vision.VisionIOPhotonVisionSim;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;

/**
 * Builds Testy's subsystems, button bindings and auto chooser.
 *
 * <p>Testy is a drive base with cameras, used to test vision and autos before the competition
 * robot exists. All the drive, vision and auto code is in MRT3216-Lib; this class only picks the
 * hardware for each mode and wires it up.
 */
public class RobotContainer implements RobotBody {
    private final SwerveDrive drive;
    private final Vision vision;

    private final CommandXboxController driver = new CommandXboxController(0);

    // Inputs for the camera mount check (see configureBindings)
    private final LoggedTunableNumber checkCamera = new LoggedTunableNumber("TransformCheck/Camera", 0);
    private final LoggedTunableNumber checkTagId = new LoggedTunableNumber("TransformCheck/TagId", 1);
    private final LoggedTunableNumber checkRobotX = new LoggedTunableNumber("TransformCheck/RobotX", 0.0);
    private final LoggedTunableNumber checkRobotY = new LoggedTunableNumber("TransformCheck/RobotY", 0.0);
    private final LoggedTunableNumber checkRobotDeg =
            new LoggedTunableNumber("TransformCheck/RobotDeg", 0.0);
    private final LoggedNetworkChooser<Command> autoChooser;

    /**
     * Sim only: fraction of wheel travel lost to slip, so odometry drifts from where the simulated
     * robot really is ({@code Drive/SimTruePose}) and vision has something to correct. Try 0.05.
     */
    private final LoggedTunableNumber simSlipFraction =
            new LoggedTunableNumber("Drive/SimSlipFraction", 0.0);

    public RobotContainer() {
        SwerveConfig config = DriveConstants.CONFIG;
        List<CameraConfig> cameras = VisionConstants.allCameras();
        VisionIO[] cameraIOs = new VisionIO[cameras.size()];

        switch (Constants.currentMode) {
            case REAL -> {
                drive =
                        new SwerveDrive(
                                config,
                                new GyroIOPigeon2(config),
                                new ModuleIOTalonFX(config, config.frontLeft()),
                                new ModuleIOTalonFX(config, config.frontRight()),
                                new ModuleIOTalonFX(config, config.backLeft()),
                                new ModuleIOTalonFX(config, config.backRight()));
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] =
                            isLimelight(i)
                                    ? new VisionIOLimelight(cameras.get(i))
                                    : new VisionIOPhotonVision(cameras.get(i));
                }
            }
            case SIM -> {
                drive =
                        new SwerveDrive(
                                config,
                                new GyroIO() {},
                                simModule(config, 0),
                                simModule(config, 1),
                                simModule(config, 2),
                                simModule(config, 3));
                // PhotonVision cameras are simulated; the Limelight has no simulation.
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] =
                            isLimelight(i)
                                    ? new VisionIO() {}
                                    : new VisionIOPhotonVisionSim(
                                            cameras.get(i), VisionConstants.FIELD, drive::getSimTruePose);
                }
            }
            default -> {
                // Replay: no hardware, every input comes from the log.
                drive =
                        new SwerveDrive(
                                config,
                                new GyroIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {},
                                new ModuleIO() {});
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] = new VisionIO() {};
                }
            }
        }

        vision =
                new Vision(
                        drive,
                        VisionConstants.FIELD,
                        VisionConstants.ALLOWED_TAGS,
                        VisionConstants.PARAMS,
                        cameras,
                        cameraIOs);

        AllianceFlipUtil.configure(
                VisionConstants.FIELD.getFieldLength(),
                VisionConstants.FIELD.getFieldWidth(),
                AllianceFlipUtil.Symmetry.ROTATIONAL);

        AutoSetup.configurePathPlanner(drive);
        autoChooser = AutoSetup.buildAutoChooser("Auto Choices");
        addTestRoutines();

        configureBindings();
    }

    private static boolean isLimelight(int cameraIndex) {
        return VisionConstants.LIMELIGHT_ENABLED
                && cameraIndex == VisionConstants.PHOTON_CAMERAS.size();
    }

    private static ModuleIO simModule(SwerveConfig config, int index) {
        return new ModuleIOSim(
                config.modules().get(index), DriveConstants.DRIVE_MOTOR, DriveConstants.STEER_MOTOR);
    }

    /** Characterization and test routines, next to the PathPlanner autos in the chooser. */
    private void addTestRoutines() {
        // Starter autos (see TestAutos). The plain PathPlanner versions are in the chooser too.
        autoChooser.add("Test - Drive Forward (timed, no path)", TestAutos.driveForwardTimed(drive));
        autoChooser.add(
                "Test - Out and Back (return check)",
                TestAutos.returnToStartCheck(drive, "Test - Out and Back"));
        autoChooser.add(
                "Test - S Curve and Back (return check)",
                TestAutos.returnToStartCheck(drive, "Test - S Curve and Back"));

        // Characterization and SysId only belong on the chooser while tuning mode is on.
        if (Constants.tuningMode) {
            autoChooser.add(
                    "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
            autoChooser.add(
                    "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
            autoChooser.add(
                    "Drive SysId (Quasistatic Forward)", drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD));
            autoChooser.add(
                    "Drive SysId (Quasistatic Reverse)", drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE));
            autoChooser.add(
                    "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD));
            autoChooser.add(
                    "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE));
        }
    }

    private void configureBindings() {
        // Left stick drives (field relative), right stick X turns.
        drive.setDefaultCommand(
                DriveCommands.joystickDrive(
                        drive,
                        DriveConstants.TELEOP,
                        () -> -driver.getLeftY(),
                        () -> -driver.getLeftX(),
                        () -> TeleopTuning.scaleTurnStick(-driver.getRightX(), DriveConstants.TELEOP.deadband())));

        // A (hold): keep driving, but hold the heading snapped to the nearest 45 degrees.
        driver.a()
                .whileTrue(
                        Commands.defer(
                                () -> {
                                    Rotation2d heading = DriveCommands.snap45(drive.getRotation());
                                    return DriveCommands.joystickDriveAtAngle(
                                            drive,
                                            DriveConstants.TELEOP,
                                            () -> -driver.getLeftY(),
                                            () -> -driver.getLeftX(),
                                            () -> heading);
                                },
                                java.util.Set.of(drive)));

        // B (hold): lock the wheels in an X.
        driver.b().whileTrue(Commands.run(drive::stopWithX, drive));

        // X (hold): drive to 1 m in front of the closest AprilTag. Good for checking vision
        // accuracy: the robot should stop square to the tag at the same spot every time.
        // The tag is chosen once, when the button goes down (not every loop, which flips the target
        // near the midpoint between two tags), with Testy's lower speed limits, and nothing happens
        // when no tag is within a few meters.
        // The deferred proxy only claims the drivetrain when a valid target exists.
        driver.x().whileTrue(Commands.deferredProxy(this::tagApproachCommand));

        // View (in Utility mode, robot at a measured pose facing a tag): check a camera's CAD
        // mount. Set the pose, tag and camera under /Tuning/TransformCheck first; results are
        // logged under Vision/TransformCheck.
        driver.view()
                .onTrue(
                        Commands.defer(
                                () ->
                                        vision.transformCheckCommand(
                                                (int) checkCamera.get(),
                                                (int) checkTagId.get(),
                                                () ->
                                                        new Pose2d(
                                                                checkRobotX.get(),
                                                                checkRobotY.get(),
                                                                Rotation2d.fromDegrees(checkRobotDeg.get()))),
                                java.util.Set.of(vision)));

        // Y: reset the heading so the robot's front faces away from our driver station.
        driver.y()
                .onTrue(
                        Commands.runOnce(
                                        () ->
                                                drive.setPose(
                                                        new Pose2d(
                                                                drive.getPose().getTranslation(),
                                                                AllianceFlipUtil.apply(Rotation2d.ZERO))),
                                        drive)
                                .ignoringDisable(true));
    }

    private Command tagApproachCommand() {
        return TagApproach.poseInFrontOfNearestTag(
                        VisionConstants.FIELD,
                        drive.getPose(),
                        TeleopTuning.MAX_TAG_DISTANCE_METERS,
                        TeleopTuning.TAG_APPROACH_DISTANCE_METERS)
                .<Command>map(target -> new DriveToPose(drive, () -> target, TeleopTuning.tagApproachConfig(), false))
                .orElseGet(Commands::none);
    }

    /** Called every loop from Lib's {@code MrtRobot.robotPeriodic()}, after the scheduler. */
    @Override
    public void periodic() {
        if (Constants.currentMode == RobotMode.SIM) {
            drive.setSimSlipFraction(simSlipFraction.get());
        }
    }

    /** The command to run in autonomous. */
    @Override
    public Command getAutonomousCommand() {
        return autoChooser.get();
    }

    public SwerveDrive getDrive() {
        return drive;
    }

    public Vision getVision() {
        return vision;
    }
}
