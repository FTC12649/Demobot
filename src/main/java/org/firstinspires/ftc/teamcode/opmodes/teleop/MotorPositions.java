package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

@Autonomous
public class MotorPositions extends LinearOpMode {
    DcMotor m1,m2,m3,m4;

    @Override
    public void runOpMode() throws InterruptedException {
        m1 = hardwareMap.get(DcMotor.class, "1");
        m2 = hardwareMap.get(DcMotor.class, "2");
        m3 = hardwareMap.get(DcMotor.class, "3");
        m4 = hardwareMap.get(DcMotor.class, "4");

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData("m1 pos", m1.getCurrentPosition());
            telemetry.addData("m2 pos", m2.getCurrentPosition());
            telemetry.addData("m3 pos", m3.getCurrentPosition());
            telemetry.addData("m4 pos", m4.getCurrentPosition());
            telemetry.update();
        }
    }
}
