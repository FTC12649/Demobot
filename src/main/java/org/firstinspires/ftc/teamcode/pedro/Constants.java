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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
//    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
//        c.name.set("pinpoint");
//        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
//        c.xPodOffset.set(-2.905093215581939);
//        c.yPodOffset.set(-6.420843169445128);
//        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
//        c.globalDistanceUnit.set(DistanceUnit.INCH);
//        c.offsetUnits.set(DistanceUnit.INCH);
//    });

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("3");
        c.frontRightName.set("2");
        c.backLeftName.set("4");
        c.backRightName.set("1");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    // "3"
    //"2"
    //"4"
    //"1"

//    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
//        c.frontLeftName.set("3");
//        c.frontRightName.set("2");
//        c.backLeftName.set("4");
//        c.backRightName.set("1");
//        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
//        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
//        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
//        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
//    });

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

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.43762983189119353);
                Controller secondaryTranslationalForward = Controller.proportional(0.16169252919932223);
                Controller primaryTranslationalLateral = Controller.proportional(0.8641169924630923);
                Controller secondaryTranslationalLateral = Controller.proportional(0.31926813908382606);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01268223527517308));
                c.brake.set(Controller.proportionalFeedforward(0.010779899983897117));

                c.headingFeedback.set(Controller.proportional(3.910710796788865));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.07917363524188191, 0.006203357656854849));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1390558227817743, 0.08071515318386521));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013706449818234438, 0.00187479512408152));

                c.maxAchievableForwardVelocity.set(78.15473914156871);
                c.maxAchievableStrafeVelocity.set(59.486500704879106);
                c.naturalForwardDeceleration.set(35.57491547244888);
                c.naturalStrafeDeceleration.set(70.87864685027328);

                c.headingDriveRatio.set(1.0);
            }
    );


    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(new TwoWheelLocalizer(hardwareMap, localizerConfig), new Mecanum(hardwareMap, drivetrainConfig), new Foresight(foresightConfig));
    }
}