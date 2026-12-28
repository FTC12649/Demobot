package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.*;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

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
//        c.forwardTicksToInches.set(0.001257514238426377);
//        c.strafeTicksToInches.set(0.0012933221357218077);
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

                c.forwardTranslational.set(Controller.proportional(0.1));
                c.strafeTranslational.set(Controller.proportional(0.1));

                c.coast.set(Controller.proportionalFeedforward(0.01242795138031768));
                c.brake.set(Controller.proportionalFeedforward(0.010563758673270028));

                c.headingFeedback.set(Controller.proportional(1));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03346790239840402, 4.478835457124304E-4));

                c.linearBrakeCoefficients.set(Matrix.diag(0.05352363017128416, 0.06022728669796995));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018792943987755136, 0.001619151719950634));

                c.maxAchievableForwardVelocity.set(83.24322949275293);
                c.maxAchievableStrafeVelocity.set(67.33821964443003);
                c.naturalForwardDeceleration.set(49.3626476579123);
                c.naturalStrafeDeceleration.set(79.70528767614367);

                c.maxDecelerationScale.set(1.0);
                c.maxAccelerationConstraint.set(350.0);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(new TwoWheelLocalizer(hardwareMap, localizerConfig), new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }
}