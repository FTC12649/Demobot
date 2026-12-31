package org.firstinspires.ftc.teamcode.pedro.procedures;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.TuningOpMode;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.util.Context;
import org.firstinspires.ftc.teamcode.util.Profiler;

import java.io.File;
import java.util.ArrayDeque;
import java.util.function.Function;

/** Ramps voltage until the robot starts moving: forward, strafe and turn, both ways each. */
public class StaticVoltageTuner extends Procedure {
    private final Function<HardwareMap, Localizer> localizer;
    private final Function<HardwareMap, Drivetrain> drivetrain;

    public StaticVoltageTuner(Function<HardwareMap, Localizer> localizer,
                              Function<HardwareMap, Drivetrain> drivetrain) {
        super("Static Voltage Tuner", "Finds the minimum voltage needed to start moving forward, strafing and turning.");
        this.localizer = localizer;
        this.drivetrain = drivetrain;
    }

    @Override
    public void run() throws InterruptedException {
        confirmation("Clear space", "Put the robot on the field with about 2 ft of clearance on all sides. "
                + "Use a charged battery. It will creep and stop several times in each step.");

        double forward = measure(StaticRamp.Axis.FORWARD);
        double strafe = measure(StaticRamp.Axis.STRAFE);
        double turn = measure(StaticRamp.Axis.TURN);

        result("minForwardVoltage", forward);
        result("minStrafeVoltage", strafe);
        result("minTurnVoltage", turn);

        code(Language.JAVA,
                "public static double minForwardVoltage = " + forward + ";\n" +
                        "public static double minStrafeVoltage = " + strafe + ";\n" +
                        "public static double minTurnVoltage = " + turn + ";");
    }

    /** Returns the larger of the two directions, so the value moves the robot either way. */
    private double measure(StaticRamp.Axis axis) throws InterruptedException {
        double[] volts = runOpMode(new StaticRamp(axis, localizer, drivetrain));
        if (volts == null) abort(axis.label + " was stopped early. Run the tuner again.");

        result(axis.label + " positive (V)", volts[0]);
        result(axis.label + " negative (V)", volts[1]);
        return Math.round(Math.max(volts[0], volts[1]) * 100) / 100.0;
    }
}

class StaticRamp extends TuningOpMode<double[]> {
    enum Axis {
        FORWARD("Forward"),
        STRAFE("Strafe"),
        TURN("Turn");

        final String label;

        Axis(String label) {
            this.label = label;
        }

        DrivePowers powers(double power) {
            switch (this) {
                case FORWARD: return new DrivePowers(power, 0, 0);
                case STRAFE: return new DrivePowers(0, power, 0);
                default: return new DrivePowers(0, 0, power);
            }
        }
    }

    private static final double RAMP_VOLTS_PER_SECOND = 0.25;
    private static final double MAX_VOLTS = 7.0;
    private static final double POWER_STEP = 0.0101;                  // just above Mecanum's default threshold
    private static final double WINDOW_SECONDS = 0.25;
    private static final double MOVED_INCHES = 0.25;                  // per window
    private static final double MOVED_RADIANS = Math.toRadians(1.5);  // per window
    private static final int TRIALS = 3;                              // per direction
    private static final long SETTLE_MS = 1000;

    private final Axis axis;
    private final Function<HardwareMap, Localizer> localizerFunction;
    private final Function<HardwareMap, Drivetrain> drivetrainFunction;

    private Localizer localizer;
    private Drivetrain drivetrain;
    private VoltageSensor battery;

    StaticRamp(Axis axis,
               Function<HardwareMap, Localizer> localizerFunction,
               Function<HardwareMap, Drivetrain> drivetrainFunction) {
        super(axis.label + " Static Voltage",
                "The robot slowly ramps up until it moves (" + axis.label.toLowerCase() + "), in both directions.", true);
        this.axis = axis;
        this.localizerFunction = localizerFunction;
        this.drivetrainFunction = drivetrainFunction;
    }

    // forward 1 V
    // strafe 1.7 V

    @Override
    protected double[] runTuningOpMode() throws InterruptedException {
        if (Context.profiler2 == null) {
            Context.profiler2 = new Profiler(new File(AppUtil.FIRST_FOLDER, "tunerProfile.csv"));
        }

        drivetrain = drivetrainFunction.apply(hardwareMap);
        localizer = localizerFunction.apply(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().next();

        waitForStart();
        localizer.setPose(Pose.zero());
        localizer.update();

        double[] totals = new double[2];
        try {
            for (int trial = 0; trial < TRIALS; trial++) {
                // Alternate directions so the robot stays roughly in place
                for (int side = 0; side < 2; side++) {
                    settle();
                    double volts = ramp(side == 0 ? 1 : -1);
                    drivetrain.stop(true);
                    if (Double.isNaN(volts)) return null;

                    totals[side] += volts;
                    telemetry.addData("Trial", "%d %s: %.2f V", trial + 1, side == 0 ? "+" : "-", volts);
                    telemetry.update();
                }
            }
        } finally {
            drivetrain.stop(true);
        }
        return new double[]{totals[0] / TRIALS, totals[1] / TRIALS};
    }

    /** Voltage at which sustained motion began, or NaN if stopped. */
    private double ramp(int direction) {
        // Each sample: time, x, y, heading, volts
        ArrayDeque<double[]> window = new ArrayDeque<>();
        ElapsedTime timer = new ElapsedTime();
        double sentPower = 0;

        while (opModeIsActive()) {
            double time = timer.seconds();
            double targetVolts = time * RAMP_VOLTS_PER_SECOND;
            if (targetVolts > MAX_VOLTS) {
                throw new IllegalStateException("No movement by " + MAX_VOLTS + " V. Check the drivetrain and localizer.");
            }

            double batteryVolts = battery.getVoltage();
            double targetPower = targetVolts / batteryVolts;
            if (targetPower - sentPower >= POWER_STEP) {
                sentPower = targetPower;
                drivetrain.drive(axis.powers(direction * sentPower), true);
            }

            localizer.update();
            Pose pose = localizer.pose();
            window.addLast(new double[]{time, pose.x(), pose.y(), pose.heading(), sentPower * batteryVolts});

            // Keep the oldest sample just at or beyond one window ago
            while (window.size() > 1) {
                double[] oldest = window.pollFirst();
                if (time - window.peekFirst()[0] < WINDOW_SECONDS) {
                    window.addFirst(oldest);
                    break;
                }
            }

            double[] old = window.peekFirst();
            if (time - old[0] >= WINDOW_SECONDS && moved(old, pose)) {
                return old[4];
            }
        }
        return Double.NaN;
    }

    private boolean moved(double[] old, Pose now) {
        if (axis == Axis.TURN) {
            return Math.abs(Angle.normalizeSigned(now.heading() - old[3])) > MOVED_RADIANS;
        }

        // Field displacement projected onto the robot's forward or left axis
        double dx = now.x() - old[1];
        double dy = now.y() - old[2];
        double cos = Math.cos(now.heading());
        double sin = Math.sin(now.heading());
        double along = axis == Axis.FORWARD ? dx * cos + dy * sin : dy * cos - dx * sin;
        return Math.abs(along) > MOVED_INCHES;
    }

    private void settle() throws InterruptedException {
        drivetrain.stop(true);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < SETTLE_MS) {
            localizer.update();
            Thread.sleep(10);
        }
    }
}