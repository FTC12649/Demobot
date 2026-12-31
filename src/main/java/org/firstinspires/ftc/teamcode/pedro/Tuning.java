package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.pedropathing.tuning.autotune.Procedure;
import com.pedropathing.tuning.autotune.Tuner;
import org.firstinspires.ftc.teamcode.pedro.procedures.*;

public class Tuning {
//    @Tuner(name = "Pinpoint Tuner")
//    public static Procedure pinpointTuner() {
//        return new PinpointTuner();
//    }

    @Tuner(name = "2 Wheel Tuner")
    public static Procedure twoWheel() {
        return new TwoWheelTuner();
    }

    @Tuner(name = "Mecanum Tuner")
    public static Procedure mecanumTuner() {
        return new MecanumTuner();
    }

    @Tuner(name = "Foresight Tuner")
    public static Procedure foresightTuner() {
        return new ForesightTuner(h -> new TwoWheelLocalizer(h, Constants.localizerConfig), h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    @Tuner(name = "Tests")
    public static Procedure tests() {
        return new Tests(h -> new Mecanum(h, Constants.drivetrainConfig), h -> new TwoWheelLocalizer(h, Constants.localizerConfig), () -> new Foresight(Constants.foresightConfig));
    }

    @Tuner(name = "SOTM Tuner")
    public static Procedure sotm() {
        return new SOTMTuner(h -> new TwoWheelLocalizer(h, Constants.localizerConfig), h -> new Mecanum(h, Constants.drivetrainConfig));
    }

    @Tuner(name = "Static Voltage Tuner")
    public static Procedure staticVoltage() {
        return new StaticVoltageTuner(
                h -> new TwoWheelLocalizer(h, Constants.localizerConfig),
                h -> new Mecanum(h, Constants.drivetrainConfig));
    }
}
