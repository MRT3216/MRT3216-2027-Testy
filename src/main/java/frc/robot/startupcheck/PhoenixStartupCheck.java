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
import org.wpilib.hardware.hal.HAL;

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
 * <p>The results are printed to the console, and written to {@code phoenix-startup-check.csv} in the
 * folder the program runs in.
 */
public final class PhoenixStartupCheck {
    private static final String RESULT = "STARTUP-CHECK ";
    private static final Path FILE = Path.of("phoenix-startup-check.csv");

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
            System.out.println(RESULT + watchOneStart(args[0].equals("fix")));
            System.exit(0);
        }
        int[] starts = new int[2];
        int[] withStuckMotor = new int[2];
        int[] failed = new int[2];
        for (int run = 0; ; run++) {
            int way = run % 2;
            String name = way == 0 ? "normal" : "fix";
            String result = startAgain(name);
            if (result == null) {
                failed[way]++;
                Thread.sleep(1000);
            } else {
                starts[way]++;
                withStuckMotor[way] += result.startsWith("stuck") ? 1 : 0;
            }
            Files.writeString(
                    FILE,
                    Instant.now() + "," + name + "," + (result == null ? "no result" : result) + "\n",
                    StandardOpenOption.CREATE,
                    StandardOpenOption.APPEND);
            System.out.printf(
                    "%s: %s. So far: normal %d of %d starts stuck, fix %d of %d, no result %d and %d%n",
                    name,
                    result,
                    withStuckMotor[0],
                    starts[0],
                    withStuckMotor[1],
                    starts[1],
                    failed[0],
                    failed[1]);
        }
    }

    /** Runs this same program once more with an argument. Its result, or null if it gave none. */
    private static String startAgain(String way) throws IOException, InterruptedException {
        // Linux only, like the robot. ProcessHandle gives no arguments when the command line is long.
        List<String> command =
                new ArrayList<>(
                        List.of(Files.readString(Path.of("/proc/self/cmdline")).split("\0")));
        command.add(way);
        Process child = new ProcessBuilder(command).redirectErrorStream(true).start();
        String result = null;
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
                suspectedAt = now;
                readings = 0;
                wrong = 0;
            } else if (now >= nextSwitch) {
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

    private static String watchOneStart(boolean fix) throws InterruptedException {
        HAL.initialize();
        double start = seconds();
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
            BaseStatusSignal.refreshAll(all);
            for (Motor motor : motors) {
                if (motor.enable.getValue() == DeviceEnableValue.Enabled) {
                    return "stopped: the robot is enabled. Disable it";
                }
                if (now < WATCH_SECS || !Double.isNaN(motor.suspectedAt)) {
                    motor.loop(now, random);
                }
            }
            Thread.sleep(5);
        }

        int switches = 0;
        int silent = 0;
        StringBuilder stuck = new StringBuilder();
        for (Motor motor : motors) {
            switches += motor.switches;
            silent += motor.mode.getStatus().isOK() ? 0 : 1;
            if (motor.isStuck()) {
                stuck.append(
                        String.format(
                                " CAN %d at %.2f s (%d of %d readings)",
                                motor.talon.getDeviceID(), motor.switchedAt, motor.wrong, motor.readings));
            }
        }
        if (silent > 0) {
            return "no answer from " + silent + " motors";
        }
        return (stuck.isEmpty() ? "ok" : "stuck:" + stuck) + "; " + switches + " switches";
    }

    private static double seconds() {
        return System.nanoTime() / 1e9;
    }
}
