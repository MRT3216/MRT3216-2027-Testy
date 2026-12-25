// Copyright (c) 2026 FRC Team 3216 (MRT3216)
// Use of this source code is governed by a BSD license that can be found in the LICENSE file.

package frc.robot.startupcheck;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusCode;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.ControlRequest;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.ControlModeValue;
import com.ctre.phoenix6.signals.DeviceEnableValue;
import frc.robot.generated.TunerConstants;
import java.io.BufferedReader;
import java.io.IOException;
import java.io.InputStreamReader;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.nio.file.Path;
import java.nio.file.StandardOpenOption;
import java.time.Instant;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import org.wpilib.hardware.hal.DriverStationJNI;
import org.wpilib.hardware.hal.HAL;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.StringPublisher;

/**
 * Looks for the Phoenix start-up fault on the real Testy: a motor that keeps an old command after its
 * control type changes about 3 s after Phoenix starts. This is a robot program of its own, for a test
 * branch only. Never merge it, and never enable the robot while it runs.
 *
 * <p>It starts Phoenix again and again in a new process, about six times a minute. Each time it
 * switches all eight drive and steer motors back and forth between two control types, both asking for
 * nothing (0 rotations per second, 0 volts), and reads back from each motor which type it follows. A
 * motor that goes on following the old type is stuck. A disabled motor reports this too (seen in
 * simulation), so nothing has to move. Every second start sends the commands the way the fix does.
 *
 * <p>What to do next is always in the NetworkTables entry {@code /StartupCheck/Status}, in plain words, and
 * in the console. Every start is listed in {@code phoenix-startup-check.csv} in the home folder.
 */
public final class PhoenixStartupCheck {
    private static final String RESULT = "STARTUP-CHECK ";
    private static final Path FILE = Path.of(System.getProperty("user.home"), "phoenix-startup-check.csv");

    /** Starts of each kind to do before it stops. None stuck in 40 means under about 1 in 13. */
    private static final int STARTS_WANTED = 40;

    /** Starts in a row without an answer before it says that something is wrong. */
    private static final int MAX_FAILURES = 3;

    /** A motor must have followed this many switches before not following one means anything. */
    private static final int FOLLOWED_FIRST = 5;

    /** How long one start is watched, seconds. In simulation the fault comes at about 3 s. */
    private static final double WATCH_SECS = 9.0;

    /** A motor gets this long to follow a new control type, seconds. */
    private static final double FOLLOW_SECS = 0.06;

    /** A motor that looks stuck is watched this long to be sure, seconds. */
    private static final double CONFIRM_SECS = 1.0;

    private static final int[] MOTORS = {
        TunerConstants.FrontLeft.DriveMotorId, TunerConstants.FrontLeft.SteerMotorId,
        TunerConstants.FrontRight.DriveMotorId, TunerConstants.FrontRight.SteerMotorId,
        TunerConstants.BackLeft.DriveMotorId, TunerConstants.BackLeft.SteerMotorId,
        TunerConstants.BackRight.DriveMotorId, TunerConstants.BackRight.SteerMotorId
    };

    private PhoenixStartupCheck() {}

    /** With no argument it starts itself again and again; with one it is one of those starts. */
    public static void main(String... args) throws Exception {
        if (args.length > 0) {
            String result = watchOneStart(args[0].equals("fix"), args[1]);
            System.out.println(RESULT + result);
            System.exit(0);
        }
        // This process never touches the motors, so it can keep the results on show all the time.
        NetworkTableInstance tables = NetworkTableInstance.getDefault();
        tables.startServer();
        StringPublisher statusEntry = tables.getStringTopic("/StartupCheck/Status").publish();
        StringPublisher lastEntry = tables.getStringTopic("/StartupCheck/LastStart").publish();
        Tally tally = new Tally();
        String status = tally.status();
        while (!tally.isDone()) {
            statusEntry.set(status);
            String name = tally.nextIsFix() ? "fix" : "normal";
            String result = startAgain(name, status);
            tally.add(name.equals("fix"), result);
            status = tally.status();
            lastEntry.set(name + ": " + result);
            record(name, result);
            System.out.println(name + ": " + result);
            System.out.println(status);
            if (!isAnswer(result)) {
                Thread.sleep(1000);
            }
        }
        while (true) { // keep the answer on show
            statusEntry.set(status);
            System.out.println(status);
            Thread.sleep(5000);
        }
    }

    private static void record(String name, String result) {
        try {
            Files.writeString(
                    FILE,
                    Instant.now() + "," + name + "," + result + "\n",
                    StandardOpenOption.CREATE,
                    StandardOpenOption.APPEND);
        } catch (IOException e) {
            System.out.println("Could not write " + FILE + ": " + e); // the results are on show anyway
        }
    }

    /** Whether a start said something about the fault, one way or the other. */
    static boolean isAnswer(String result) {
        return result.startsWith("ok") || result.startsWith("stuck");
    }

    /** Counts the starts and says in plain words what they mean so far. */
    static final class Tally {
        private int normal = 0;
        private int normalStuck = 0;
        private int fix = 0;
        private int fixStuck = 0;
        private int failuresInARow = 0;
        private String lastFailure = "";

        boolean nextIsFix() {
            return fix < normal;
        }

        boolean isDone() {
            return normal >= STARTS_WANTED && fix >= STARTS_WANTED;
        }

        void add(boolean isFix, String result) {
            if (!isAnswer(result)) {
                failuresInARow++;
                lastFailure = result;
                return;
            }
            failuresInARow = 0;
            int stuck = result.startsWith("stuck") ? 1 : 0;
            if (isFix) {
                fix++;
                fixStuck += stuck;
            } else {
                normal++;
                normalStuck += stuck;
            }
        }

        String status() {
            String counts =
                    String.format(
                            "Normal commands: %d of %d starts stuck. With the fix: %d of %d.",
                            normalStuck, normal, fixStuck, fix);
            if (failuresInARow >= MAX_FAILURES) {
                return "NO ANSWER: " + lastFailure + ". " + counts;
            }
            if (!isDone()) {
                return "RUNNING, keep waiting. " + counts;
            }
            String answer;
            if (fixStuck > 0) {
                answer = "DONE: THE FIX DID NOT WORK. ";
            } else if (normalStuck > 0) {
                answer = "DONE: FAULT FOUND, AND THE FIX STOPS IT. ";
            } else {
                answer = "DONE: FAULT NOT SEEN. ";
            }
            return answer + counts;
        }
    }

    /** Runs this same program once more with an argument. Its result, or what went wrong. */
    private static String startAgain(String way, String status) throws IOException, InterruptedException {
        // Linux only, like the robot. ProcessHandle gives no arguments when the command line is long.
        List<String> command =
                new ArrayList<>(
                        List.of(Files.readString(Path.of("/proc/self/cmdline")).split("\0")));
        command.add(way);
        command.add(status);
        Process child = new ProcessBuilder(command).redirectErrorStream(true).start();
        String result = "the program stopped without an answer";
        try (BufferedReader output =
                new BufferedReader(
                        new InputStreamReader(child.getInputStream(), StandardCharsets.UTF_8))) {
            for (String line = output.readLine(); line != null; line = output.readLine()) {
                int at = line.indexOf(RESULT);
                if (at >= 0) {
                    result = line.substring(at + RESULT.length());
                } else if (line.contains("nitialization is complete") || line.contains("rror")) {
                    System.out.println("    " + line);
                }
            }
        }
        child.waitFor();
        return result;
    }

    /** One motor, switched back and forth until it looks stuck. */
    private static final class Motor {
        private final TalonFX talon;
        private final StatusSignal<ControlModeValue> mode;
        private final StatusSignal<DeviceEnableValue> enable;
        private final ControlRequest[] requests = {new VelocityVoltage(0.0), new VoltageOut(0.0)};
        private int asked = 0;
        private double switchedAt = 0.0;
        private double nextSwitch = 0.0;
        private int switches = 0;
        private int followed = 0;
        private boolean unclear = false;
        private double suspectedAt = Double.NaN;
        private int readings = 0;
        private int wrong = 0;

        Motor(int id, boolean fix) {
            talon = fix ? new SentOnce(id) : new TalonFX(id, TunerConstants.kCANBus);
            mode = talon.getControlMode(false);
            enable = talon.getDeviceEnable(false);
        }

        boolean follows() {
            return mode.getValue().name().startsWith(asked == 0 ? "Velocity" : "Voltage");
        }

        void loop(double now, Random random) {
            boolean settled = now - switchedAt > FOLLOW_SECS;
            if (!Double.isNaN(suspectedAt)) {
                readings++;
                wrong += follows() ? 0 : 1;
                if (now - suspectedAt > CONFIRM_SECS && !isStuck()) {
                    suspectedAt = Double.NaN; // only a late reading
                }
            } else if (settled && switches > 0 && mode.getStatus().isOK() && !follows()) {
                unclear = followed < FOLLOWED_FIRST;
                suspectedAt = now;
                readings = 0;
                wrong = 0;
            } else if (now >= nextSwitch) {
                followed += switches > 0 && follows() ? 1 : 0;
                asked = 1 - asked;
                switches++;
                switchedAt = now;
                nextSwitch = now + FOLLOW_SECS + 0.02 + 0.04 * random.nextDouble();
            }
            talon.setControl(requests[asked]);
        }

        /** Still following the old type in a tenth of the readings, long after it was told to stop. */
        boolean isStuck() {
            return !Double.isNaN(suspectedAt) && readings >= 50 && wrong >= readings / 10;
        }
    }

    /** What MRT3216-Lib's OneShotTalonFX does: every command is sent once and never repeated. */
    private static final class SentOnce extends TalonFX {
        SentOnce(int id) {
            super(id, TunerConstants.kCANBus);
        }

        @Override
        protected StatusCode setControlPrivate(ControlRequest request) {
            return super.setControlPrivate(request.withUpdateFreqHz(0.0));
        }
    }

    private static String watchOneStart(boolean fix, String status) throws InterruptedException {
        HAL.initialize();
        double start = seconds();
        double nextLine = 1.0;
        List<Motor> motors = new ArrayList<>();
        List<BaseStatusSignal> signals = new ArrayList<>();
        for (int id : MOTORS) {
            Motor motor = new Motor(id, fix);
            motors.add(motor);
            signals.add(motor.mode);
            signals.add(motor.enable);
        }
        BaseStatusSignal[] all = signals.toArray(BaseStatusSignal[]::new);
        BaseStatusSignal.setUpdateFrequencyForAll(100.0, all);

        Random random = new Random();
        for (double now = 0.0; now < WATCH_SECS + CONFIRM_SECS; now = seconds() - start) {
            if (now >= nextLine) { // the Driver Station needs a moment to connect after each start
                DriverStationJNI.sendConsoleLine(status);
                nextLine += 3.0;
            }
            BaseStatusSignal.refreshAll(all);
            for (Motor motor : motors) {
                if (motor.enable.getValue() == DeviceEnableValue.Enabled) {
                    return "the robot is ENABLED, disable it";
                }
                if (now < WATCH_SECS || !Double.isNaN(motor.suspectedAt)) {
                    motor.loop(now, random);
                }
            }
            Thread.sleep(5);
        }

        int switches = 0;
        int silent = 0;
        int unclear = 0;
        StringBuilder stuck = new StringBuilder();
        for (Motor motor : motors) {
            switches += motor.switches;
            silent += motor.mode.getStatus().isOK() ? 0 : 1;
            if (motor.isStuck() && motor.unclear) {
                unclear++;
            } else if (motor.isStuck()) {
                stuck.append(
                        String.format(
                                " CAN %d at %.2f s (%d of %d readings)",
                                motor.talon.getDeviceID(), motor.switchedAt, motor.wrong, motor.readings));
            }
        }
        if (silent > 0) {
            return silent + " of " + motors.size() + " motors do not answer";
        }
        if (unclear > 0) {
            return unclear + " motors do not say what they follow while disabled";
        }
        return (stuck.isEmpty() ? "ok" : "stuck:" + stuck) + "; " + switches + " switches";
    }

    private static double seconds() {
        return System.nanoTime() / 1e9;
    }
}
