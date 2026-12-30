// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot;

import frc.robot.auto.TestAutos;
import frc.robot.constants.DriveConstants;
import frc.robot.constants.TeleopTuning;
import frc.robot.constants.VisionConstants;
import frc.robot.vision.TagMap;
import frc.robot.vision.TagMapInterlock;
import frc.robot.vision.VisionConfirmation;
import java.util.List;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;
import org.mrt3216.lib.auto.AutoSetup;
import org.mrt3216.lib.auto.BLineFollower;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.drive.DriveCommands;
import org.mrt3216.lib.drive.DriveFactory;
import org.mrt3216.lib.drive.SwerveConfig;
import org.mrt3216.lib.drive.SwerveDrive;
import org.mrt3216.lib.robot.RobotBody;
import org.mrt3216.lib.robot.RobotMode;
import org.mrt3216.lib.util.AllianceFlipUtil;
import org.mrt3216.lib.util.FieldFrame;
import org.mrt3216.lib.util.LoggedTunableNumber;
import org.mrt3216.lib.vision.CameraConfig;
import org.mrt3216.lib.vision.Vision;
import org.mrt3216.lib.vision.VisionIO;
import org.mrt3216.lib.vision.VisionIOLimelight;
import org.mrt3216.lib.vision.VisionIOPhotonVision;
import org.mrt3216.lib.vision.VisionIOPhotonVisionSim;
import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandXboxController;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
import org.wpilib.tunable.Selectable;
import org.wpilib.tunable.Tunables;
import org.wpilib.util.Alert;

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
    private final TagMap tagMap;
    private final TagMapInterlock tagMapInterlock;
    private final VisionConfirmation visionConfirmation;

    private final Alert practiceMapAlert;
    private final Alert tagMapLoadFailedAlert;
    private final Alert visionBlockedAlert =
            new Alert(
                    "Vision/TagMap/PracticeMapOnField",
                    "Practice tag map on a real field, or a tag map failed to load: vision and"
                            + " drive-to-tag are OFF until restart. Fix the layout file, or upload and"
                            + " check the official layout on every PhotonVision coprocessor (and"
                            + " Limelight) and clear VisionConstants.PRACTICE_TAG_MAP. Then redeploy.",
                    Alert.Level.HIGH);

    private final CommandXboxController driver = new CommandXboxController(0);
    private final StartHeading startHeading = new StartHeading();
    private final Command holdHeading;

    // Inputs for the camera mount check (see configureBindings)
    private final LoggedTunableNumber checkCamera = new LoggedTunableNumber("TransformCheck/Camera", 0);
    private final LoggedTunableNumber checkTagId = new LoggedTunableNumber("TransformCheck/TagId", 1);
    private final LoggedTunableNumber checkRobotX = new LoggedTunableNumber("TransformCheck/RobotX", 0.0);
    private final LoggedTunableNumber checkRobotY = new LoggedTunableNumber("TransformCheck/RobotY", 0.0);
    private final LoggedTunableNumber checkRobotDeg =
            new LoggedTunableNumber("TransformCheck/RobotDeg", 0.0);
    private final Selectable<Command> autoChooser = new Selectable<>();
    private final BLineFollower paths;

    /**
     * Sim only: fraction of wheel travel lost to slip, so odometry drifts from where the simulated
     * robot really is ({@code Drive/SimTruePose}) and vision has something to correct. Try 0.05.
     */
    private final LoggedTunableNumber simSlipFraction =
            new LoggedTunableNumber("Drive/SimSlipFraction", 0.0);

    public RobotContainer() {
        SwerveConfig config = DriveConstants.CONFIG;
        tagMap =
                TagMap.load(
                        VisionConstants.PRACTICE_TAG_MAP,
                        Filesystem.getDeployDirectory().toPath(),
                        VisionConstants.OFFICIAL);
        tagMapInterlock = new TagMapInterlock(tagMap, RobotState::isFMSAttached);
        practiceMapAlert =
                new Alert(
                        "Vision/TagMap/Practice",
                        "Practice tag map " + tagMap.name() + " loaded. Not for events.",
                        Alert.Level.MEDIUM);
        practiceMapAlert.set(tagMap.practice());
        tagMapLoadFailedAlert =
                new Alert(
                        "Vision/TagMap/LoadFailed",
                        "Tag map not loaded; vision and drive-to-tag are OFF: "
                                + tagMap.loadError().orElse(""),
                        Alert.Level.HIGH);
        tagMapLoadFailedAlert.set(tagMap.loadError().isPresent());

        // Must be added before the drive: periodic callbacks run in the order they were added, and the
        // drive's odometry update hides a pose reset (see VisionConfirmation). A reset can come from
        // a command, or from an auto that starts before the scheduler runs.
        Scheduler.getDefault().addPeriodic(this::everyLoopBeforeTheDrive);

        List<CameraConfig> cameras = VisionConstants.allCameras();
        VisionIO[] cameraIOs = new VisionIO[cameras.size()];

        // The factory picks the drive hardware for the mode. Tests: RobotSimTest runs SIM through this
        // class; TestyDriveFactoryTest checks REAL's hardware classes and module order, and that
        // REPLAY builds with no hardware. Real CAN devices are only checked on the robot.
        drive = DriveFactory.create(Constants.currentMode, config, DriveConstants.STEER_MOTOR);
        switch (Constants.currentMode) {
            case REAL -> {
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] =
                            isLimelight(i)
                                    ? new VisionIOLimelight(cameras.get(i))
                                    : new VisionIOPhotonVision(cameras.get(i));
                }
            }
            case SIM -> {
                // PhotonVision cameras are simulated; the Limelight has no simulation.
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] =
                            isLimelight(i)
                                    ? new VisionIO() {}
                                    : new VisionIOPhotonVisionSim(
                                            cameras.get(i), tagMap.field(), drive::getSimTruePose);
                }
            }
            default -> {
                // Replay: camera inputs come from the log.
                for (int i = 0; i < cameras.size(); i++) {
                    cameraIOs[i] = new VisionIO() {};
                }
            }
        }

        visionConfirmation =
                new VisionConfirmation(
                        drive,
                        drive::getPose,
                        TeleopTuning.MAX_VISION_AGE_SECS,
                        TeleopTuning.MAX_VISION_DISAGREEMENT_METERS,
                        TeleopTuning.MAX_VISION_HEADING_ERROR_RAD);
        vision =
                new Vision(
                        TagMap.gate(visionConfirmation.watchedDrive(), tagMapInterlock::blocked),
                        tagMap.field(),
                        VisionConstants.ALLOWED_TAGS,
                        VisionConstants.PARAMS,
                        cameras,
                        cameraIOs);

        // Alliance flipping always uses the official field size: paths are drawn on the official
        // field, even when a practice tag map is loaded.
        AllianceFlipUtil.configure(
                VisionConstants.FIELD.getFieldLength(),
                VisionConstants.FIELD.getFieldWidth(),
                AllianceFlipUtil.Symmetry.ROTATIONAL);

        paths =
                AutoSetup.configureBLine(
                        drive,
                        DriveConstants.PATH_TRANSLATION_KP,
                        DriveConstants.PATH_ROTATION_KP,
                        DriveConstants.PATH_CROSS_TRACK_KP);
        addTestRoutines();
        Tunables.publish("Auto Choices", autoChooser);

        holdHeading =
                drive.run(
                                co -> {
                                    Rotation2d heading = DriveCommands.snap45(drive.getRotation());
                                    co.await(
                                            DriveCommands.joystickDriveAtAngle(
                                                    drive,
                                                    DriveConstants.TELEOP,
                                                    () -> -driver.getLeftY(),
                                                    () -> -driver.getLeftX(),
                                                    () -> heading));
                                })
                        .named("Hold Nearest 45");
        configureBindings();
    }

    private void everyLoopBeforeTheDrive() {
        // Before any button or drive command runs in this loop. Never during an auto: it drives on the
        // heading it set itself. getAutonomousCommand() does it before the auto starts.
        if (!RobotState.isAutonomousEnabled()) {
            updateStartHeading();
        }
        visionConfirmation.checkForReset(Timer.getTimestamp());
    }

    private static boolean isLimelight(int cameraIndex) {
        return VisionConstants.LIMELIGHT_ENABLED
                && cameraIndex == VisionConstants.PHOTON_CAMERAS.size();
    }

    /** Characterization and test routines, in the chooser. */
    private void addTestRoutines() {
        // Starter autos (see TestAutos).
        autoChooser.add("Test - Drive Forward (timed, no path)", TestAutos.driveForwardTimed(drive));
        autoChooser.add("Test - Drive Forward 2m", TestAutos.followOnce(paths, "Forward 2m"));
        autoChooser.add("Test - Out and Back (return check)", TestAutos.outAndBack(drive, paths));
        autoChooser.add("Test - S Curve", TestAutos.followOnce(paths, "S Curve"));
        autoChooser.add(
                "Test - S Curve and Back (return check)", TestAutos.sCurveAndBack(drive, paths));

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
        driver.a().whileTrue(holdHeading);

        // B (hold): lock the wheels in an X. While B is held, A, X and Menu do nothing: any of them
        // would end the lock, and the sticks would drive with B still held.
        driver.b()
                .whileTrue(
                        drive.runRepeatedly(drive::stopWithX)
                                .withPriority(Command.DEFAULT_PRIORITY + 1)
                                .named("X Lock"));

        // X (hold): drive to 1 m in front of the closest AprilTag. Good for checking vision
        // accuracy: the robot should stop square to the tag at the same spot every time.
        // Latch the target on press. The command only takes the drive when a valid target exists.
        // The guard also cancels the command if a practice tag map trips the field interlock.
        // With no recent camera confirmation of the robot's position, X does nothing.
        tagMapInterlock
                .guard(driver.x())
                .whileTrue(
                        TagApproach.latchedApproach(
                                this::tagApproachTarget,
                                target ->
                                        new DriveToPose(
                                                drive, () -> target, TeleopTuning.tagApproachConfig(), false)));

        // View (in Utility mode, robot at a measured pose facing a tag): check a camera's CAD
        // mount. Set the pose, tag and camera under /Tuning/TransformCheck first; results are
        // logged under Vision/TransformCheck.
        driver.view()
                .onTrue(
                        // Requires nothing, so it works while disabled, when the robot stands still.
                        Command.noRequirements(
                                        co ->
                                                co.await(
                                                        vision.transformCheckCommand(
                                                                (int) checkCamera.get(),
                                                                (int) checkTagId.get(),
                                                                () ->
                                                                        new Pose2d(
                                                                                checkRobotX.get(),
                                                                                checkRobotY.get(),
                                                                                Rotation2d.fromDegrees(checkRobotDeg.get())))))
                                .named("Camera Mount Check"));

        // Menu (Start): reset the heading so the robot's front faces away from our driver station.
        // Enabled, it takes the drive, which ends whatever was driving: a drive to a tag would go on to
        // a target that is wrong in the new heading. A command that requires the drive cannot start
        // while disabled, and there is nothing to end then.
        Command takeTheDrive = drive.run(co -> resetHeading()).named("Reset Heading, Enabled");
        driver.menu()
                .onTrue(
                        Command.noRequirements(
                                        co -> {
                                            if (RobotState.isEnabled()) {
                                                co.await(takeTheDrive);
                                            } else {
                                                resetHeading();
                                            }
                                        })
                                .named("Reset Heading"));
    }

    private void resetHeading() {
        Optional<Alliance> alliance = MatchState.getAlliance();
        startHeading.setByDriver(alliance);
        faceAwayFromDrivers(alliance);
    }

    /** Corrects the heading for our alliance when it has to (see {@link StartHeading}). */
    private void updateStartHeading() {
        double now = Timer.getTimestamp();
        visionConfirmation.checkForReset(now); // a reset takes back what a camera confirmed
        boolean confirmed = !Double.isNaN(visionConfirmation.ageSecs(now)); // at any age: the gyro holds it

        boolean enabled = RobotState.isEnabled(); // before the alliance, see StartHeading.update
        Optional<Alliance> alliance = MatchState.getAlliance();
        switch (startHeading.update(enabled, alliance, confirmed)) {
            case FACE_AWAY -> faceAwayFromDrivers(alliance);
            case TURN_AROUND -> {
                setHeading(drive.getRotation().plus(Rotation2d.PI));
                Scheduler.getDefault().cancel(holdHeading); // it would spin the robot to the old heading; press A again
            }
            case NONE -> {}
        }
    }

    /**
     * Sets the heading to "front faces away from our drivers". Takes the alliance because the real
     * Driver Station can change it between two reads in the same loop.
     */
    private void faceAwayFromDrivers(Optional<Alliance> alliance) {
        setHeading(FieldFrame.CURRENT.awayFromDrivers(alliance.orElse(Alliance.BLUE)));
    }

    /** Sets the heading; X and Y stay. */
    private void setHeading(Rotation2d heading) {
        drive.setPose(new Pose2d(drive.getPose().getTranslation(), heading));
    }

    /**
     * The X-button target, or empty when there is none or vision has not confirmed the robot's
     * position recently: the tag would then be picked, and driven to, from a wrong pose.
     */
    private Optional<Pose2d> tagApproachTarget() {
        double now = Timer.getTimestamp();
        visionConfirmation.checkForReset(now); // a command may have reset it this loop
        if (!visionConfirmation.isConfirmed(now)) {
            double age = visionConfirmation.ageSecs(now);
            DriverStationErrors.reportWarning(
                    "X (drive to tag) ignored, no recent vision: "
                            + (Double.isNaN(age)
                                    ? "no camera agrees with the robot's position and heading. Show it a tag; if that does"
                                            + " not help, reset the heading."
                                    : String.format(
                                            "a camera last confirmed the robot's position %.1f s ago.", age)),
                    false);
            return Optional.empty();
        }
        return tagMapInterlock
                .fieldForDriving()
                .flatMap(
                        field ->
                                TagApproach.poseInFrontOfNearestTag(
                                        field,
                                        drive.getPose(),
                                        TeleopTuning.MAX_TAG_DISTANCE_METERS,
                                        TeleopTuning.TAG_APPROACH_DISTANCE_METERS,
                                        TeleopTuning.ROBOT_LENGTH_WITH_BUMPERS_METERS,
                                        TeleopTuning.ROBOT_WIDTH_WITH_BUMPERS_METERS));
    }

    /** Called every loop from Lib's {@code MrtRobot.robotPeriodic()}, after the scheduler. */
    @Override
    public void periodic() {
        boolean blocked = tagMapInterlock.blocked();
        visionBlockedAlert.set(blocked);
        Logger.recordOutput("Vision/TagMap/Name", tagMap.name());
        Logger.recordOutput("Vision/TagMap/Practice", tagMap.practice());
        Logger.recordOutput("Vision/TagMap/FusionBlocked", blocked);
        double now = Timer.getTimestamp();
        visionConfirmation.checkForReset(now);
        Logger.recordOutput("Vision/Confirmation/Confirmed", visionConfirmation.isConfirmed(now));
        Logger.recordOutput("Vision/Confirmation/AgeSec", visionConfirmation.ageSecs(now));

        if (Constants.currentMode == RobotMode.SIM) {
            drive.setSimSlipFraction(simSlipFraction.get());
        }
    }

    /**
     * The command to run in autonomous. Lib asks for it when auto starts and starts it before the
     * scheduler runs, so the heading is set here first: later would undo the auto's own start pose.
     */
    @Override
    public Command getAutonomousCommand() {
        updateStartHeading();
        return autoChooser.getSelected();
    }

    public SwerveDrive getDrive() {
        return drive;
    }

    /** Builds path-following commands from BLine path files. */
    public BLineFollower getPaths() {
        return paths;
    }

    public Vision getVision() {
        return vision;
    }
}
