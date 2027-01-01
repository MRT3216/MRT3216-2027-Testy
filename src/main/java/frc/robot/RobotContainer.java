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
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.mrt3216.lib.auto.AutoSetup;
import org.mrt3216.lib.auto.DriveToPose;
import org.mrt3216.lib.drive.DriveCommands;
import org.mrt3216.lib.drive.DriveFactory;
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
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.button.CommandGenericHID;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.XboxController;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.system.Filesystem;
import org.wpilib.system.Timer;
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

    /** X must be let go and pressed again before it works (see {@link #xMayDrive}). */
    private boolean xNeedsANewPress = false;

    /** Menu was held during auto, so it must be let go and pressed again before it works. */
    private boolean menuNeedsANewPress = false;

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

        // Must be created before the drive: subsystems run in the order they were created, and the
        // drive's odometry update hides a pose reset (see VisionConfirmation). A reset can come from
        // a command, or from an auto that starts before the scheduler runs.
        new SubsystemBase("PoseResetCheck") {
            @Override
            public void periodic() {
                // Before any button or drive command runs in this loop. Never during an auto: it drives
                // on the heading it set itself. getAutonomousCommand() does it before the auto starts.
                if (!RobotState.isAutonomousEnabled()) {
                    updateStartHeading();
                }
                visionConfirmation.checkForReset(Timer.getTimestamp());
            }
        };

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
        visionConfirmation.refusalsFrom(vision::lastHeadingRefusalSecs);

        // Alliance flipping always uses the official field size: paths are drawn on the official
        // field, even when a practice tag map is loaded.
        AllianceFlipUtil.configure(
                VisionConstants.FIELD.getFieldLength(),
                VisionConstants.FIELD.getFieldWidth(),
                AllianceFlipUtil.Symmetry.ROTATIONAL);

        AutoSetup.configurePathPlanner(drive);
        autoChooser = AutoSetup.buildAutoChooser("Auto Choices");
        addTestRoutines();

        holdHeading =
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
                        java.util.Set.of(drive));
        configureBindings();
    }

    private static boolean isLimelight(int cameraIndex) {
        return VisionConstants.LIMELIGHT_ENABLED
                && cameraIndex == VisionConstants.PHOTON_CAMERAS.size();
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

    /**
     * True while the button is held and the driver has the robot: enabled, and not in auto. A button
     * already down when teleop starts then counts as pressed at that moment. The button alone would
     * do nothing until pressed again, since {@code whileTrue} only starts a command on the change to
     * pressed, and no command starts while the robot is disabled.
     */
    private static Trigger whileDriverEnabled(Trigger button) {
        return button.and(() -> RobotState.isEnabled() && !RobotState.isAutonomous());
    }

    /** True while auto is enabled. False while disabled before a match, even with auto selected. */
    private static boolean autoIsRunning() {
        return RobotState.isEnabled() && RobotState.isAutonomous();
    }

    private void configureBindings() {
        // Left stick drives (field relative), right stick X turns. In auto the sticks count as let go:
        // this command also runs when an auto has finished early, or when none was chosen.
        drive.setDefaultCommand(
                DriveCommands.joystickDrive(
                        drive,
                        DriveConstants.TELEOP,
                        () -> autoIsRunning() ? 0.0 : -driver.getLeftY(),
                        () -> autoIsRunning() ? 0.0 : -driver.getLeftX(),
                        () ->
                                autoIsRunning()
                                        ? 0.0
                                        : TeleopTuning.scaleTurnStick(
                                                -driver.getRightX(), DriveConstants.TELEOP.deadband())));

        // A (hold): keep driving, but hold the heading snapped to the nearest 45 degrees.
        whileDriverEnabled(driver.a()).whileTrue(holdHeading);

        // B (hold): lock the wheels in an X.
        whileDriverEnabled(driver.b()).whileTrue(Commands.run(drive::stopWithX, drive));

        // X (hold): drive to 1 m in front of the closest AprilTag. Good for checking vision
        // accuracy: the robot should stop square to the tag at the same spot every time.
        // Latch the target on press. The proxy only takes the drive when a valid target exists.
        // The guard also cancels the command if a practice tag map trips the field interlock.
        // With no recent camera confirmation of the robot's position, X does nothing.
        // A firm stick push ends the drive, and it stays ended until X is pressed again. Auto ignores X.
        // Not whileDriverEnabled: the robot must not drive itself as soon as it is enabled.
        tagMapInterlock
                .guard(new Trigger(this::xMayDrive))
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
                .onTrue(Commands.defer(this::transformCheck, java.util.Set.of(vision)));

        // Menu (Start), held for half a second: reset the heading so the robot's front faces away
        // from our driver station. A stray press would leave the sticks steering the wrong way, so a
        // quick one does nothing. Works while disabled, but not during auto, which it would end.
        // It ends A, B or X until that button is pressed again: A holds a heading from before the reset.
        new Trigger(this::menuMayReset)
                .debounce(TeleopTuning.HEADING_RESET_HOLD_SECS)
                .onTrue(
                        Commands.runOnce(
                                        () -> {
                                            Optional<Alliance> alliance = MatchState.getAlliance();
                                            startHeading.setByDriver(alliance);
                                            faceAwayFromDrivers(alliance);
                                        },
                                        drive)
                                .ignoringDisable(true));
    }

    /**
     * The mount check for the camera and tag typed under /Tuning/TransformCheck. A mistyped number
     * only logs an error: an exception here would stop the robot program.
     */
    private Command transformCheck() {
        int camera = (int) checkCamera.get();
        int tagId = (int) checkTagId.get();
        int cameraCount = VisionConstants.allCameras().size();
        String error = "";
        if (camera < 0 || camera >= cameraCount) {
            error = "No camera " + camera + ": use 0 to " + (cameraCount - 1);
        } else if (tagMap.field().getTagPose(tagId).isEmpty()) {
            error = "No tag " + tagId + " on the field";
        }
        Logger.recordOutput("Vision/TransformCheck/Error", error);
        if (!error.isEmpty()) {
            return Commands.none();
        }
        return vision.transformCheckCommand(
                camera,
                tagId,
                () ->
                        new Pose2d(
                                checkRobotX.get(),
                                checkRobotY.get(),
                                Rotation2d.fromDegrees(checkRobotDeg.get())));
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
                holdHeading.cancel(); // it would spin the robot to the old heading; press A again
            }
            case NONE -> {}
        }
    }

    /**
     * Sets the heading to "front faces away from our drivers". Takes the alliance because the real
     * Driver Station can change it between two reads in the same loop.
     */
    private void faceAwayFromDrivers(Optional<Alliance> alliance) {
        boolean red = alliance.orElse(Alliance.BLUE) == Alliance.RED;
        setHeading(AllianceFlipUtil.apply(Rotation2d.ZERO, red));
    }

    /** Sets the heading; X and Y stay. */
    private void setHeading(Rotation2d heading) {
        drive.setPose(new Pose2d(drive.getPose().getTranslation(), heading));
    }

    /**
     * True while X is held, until a stick is pushed firmly; then false until X is let go and pressed
     * again. X held during auto also needs a new press, so it neither takes the robot from the auto
     * nor drives it as teleop starts. Part of the button, not an {@code until} on the command: the
     * scheduler reads buttons before it runs commands, so the drive to the tag does not run even once
     * more after the push.
     */
    private boolean xMayDrive() {
        boolean held = driver.x().getAsBoolean();
        xNeedsANewPress = held && (xNeedsANewPress || driverPushesAStickFirmly() || autoIsRunning());
        return held && !xNeedsANewPress;
    }

    /** True while Menu is held, unless it was held during auto: then it needs a new press. */
    private boolean menuMayReset() {
        boolean held = driver.menu().getAsBoolean();
        menuNeedsANewPress = held && (menuNeedsANewPress || autoIsRunning());
        return held && !menuNeedsANewPress;
    }

    /**
     * True when the driver is asking to drive or turn: the left stick is past halfway from its center
     * in any direction, or the right stick is past halfway to either side. Raw axes, because {@code
     * getLeftX()} and the others take out a deadband and stretch the rest: 0.5 there is not halfway.
     */
    private boolean driverPushesAStickFirmly() {
        CommandGenericHID raw = driver.getHID();
        double leftX = raw.getRawAxis(XboxController.Axis.LEFT_X.value);
        double leftY = raw.getRawAxis(XboxController.Axis.LEFT_Y.value);
        double rightX = raw.getRawAxis(XboxController.Axis.RIGHT_X.value);
        return Math.hypot(leftX, leftY) > TeleopTuning.FIRM_STICK_PUSH
                || Math.abs(rightX) > TeleopTuning.FIRM_STICK_PUSH;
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
                                            + " not help, hold Menu to reset the heading."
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
        return autoChooser.get();
    }

    public SwerveDrive getDrive() {
        return drive;
    }

    public Vision getVision() {
        return vision;
    }
}
