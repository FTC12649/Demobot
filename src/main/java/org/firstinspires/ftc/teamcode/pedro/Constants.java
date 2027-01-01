package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.RevHubIMU;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.control.pedro.Controller;
import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.util.Context;

import static org.firstinspires.ftc.teamcode.subsystems.Drivetrain.staticDeadZoneFeedforward;

public class Constants {
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("3");
        c.frontRightName.set("4");
        c.backLeftName.set("2");
        c.backRightName.set("1");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });


    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("4");
        c.yPodName.set("3");
        c.imuName.set("imu");
        c.xPodOffset.set(2.8054306530902453);
        c.yPodOffset.set(-1.902325545332759);
        c.forwardTicksToInches.set(1/946.15);
        c.strafeTicksToInches.set(1/946.15);
        c.xPodDirection.set(Encoder.FORWARD);
        c.yPodDirection.set(Encoder.FORWARD);
        c.imu.set(new RevHubIMU(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
        )));
    });

//    public static ForesightConfig foresightConfig = new ForesightConfig(
//            c -> {
//                Controller primaryTranslationalForward = Controller.proportional(0.15999788229010253);
//                Controller secondaryTranslationalForward = Controller.proportional(0.05911494228404021);
//                Controller primaryTranslationalLateral = Controller.proportional(0.8208701054136043);
//                Controller secondaryTranslationalLateral = Controller.proportional(0.3032895698971449);
//
//                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
//                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));
//
//                c.coast.set(Controller.proportionalFeedforward(0.01242795138031768));
//                c.brake.set(Controller.proportionalFeedforward(0.010563758673270028));
//
//                c.headingFeedback.set(Controller.proportional(1));
//                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03346790239840402, 4.478835457124304E-4));
//
//                c.linearBrakeCoefficients.set(Matrix.diag(0.05352363017128416, 0.06022728669796995));
//                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018792943987755136, 0.001619151719950634));
//
//                c.maxAchievableForwardVelocity.set(83.24322949275293);
//                c.maxAchievableStrafeVelocity.set(67.33821964443003);
//                c.naturalForwardDeceleration.set(49.3626476579123);
//                c.naturalStrafeDeceleration.set(79.70528767614367);
//            }
//    );

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.15999788229010253);
                Controller secondaryTranslationalForward = Controller.proportional(0.05911494228404021);
                Controller primaryTranslationalLateral = Controller.proportional(0.8208701054136043);
                Controller secondaryTranslationalLateral = Controller.proportional(0.3032895698971449);

                c.forwardTranslational.set(Controller.proportional(0.3));
                c.strafeTranslational.set(Controller.proportional(0.3));

                c.coast.set(Controller.proportionalFeedforward(0.01242795138031768));
                c.brake.set(Controller.proportionalFeedforward(0.010563758673270028));

                c.headingStaticFF.set((t,e) -> staticDeadZoneFeedforward(() -> Drivetrain.minTurnVoltage / Context.cachedVoltage, () -> Math.toRadians(3)).calculate(t,e));

                c.headingFeedback.set(Controller.proportional(2));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03346790239840402, 4.478835457124304E-4));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05352363017128416, 0.06022728669796995));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018792943987755136, 0.001619151719950634));

                c.maxAchievableForwardVelocity.set(83.24322949275293);
                c.maxAchievableStrafeVelocity.set(67.33821964443003);
                c.naturalForwardDeceleration.set(49.3626476579123);
                c.naturalStrafeDeceleration.set(79.70528767614367);

                c.maxDecelerationScale.set(1.0); // turns on coasting mode. if this number is less than 1, it will decelerate even slower
                c.coastDownToVelocity.set(40.0); // stops coasting and starts braking at 40 in/s
                c.maxAccelerationConstraint.set(150.0); // limits acceleration to 150 in/s/s

                c.holdPointHeadingScaling.set(0.5);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(new TwoWheelLocalizer(hardwareMap, localizerConfig), new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }
}