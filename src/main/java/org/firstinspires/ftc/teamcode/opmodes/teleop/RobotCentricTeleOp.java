package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Robot-Centric Mecanum TeleOp", group = "Linear OpMode")
public class RobotCentricTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() {
        // 1. Map motors to the Robot Controller configuration names
        DcMotor frontLeftMotor  = hardwareMap.get(DcMotor.class, "3");
        DcMotor backLeftMotor   = hardwareMap.get(DcMotor.class, "2");
        DcMotor frontRightMotor = hardwareMap.get(DcMotor.class, "4");
        DcMotor backRightMotor  = hardwareMap.get(DcMotor.class, "1");

        frontLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeftMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        // 3. Set motors to brake when power is 0 for tighter control
        frontLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Wait for the driver to press PLAY
        waitForStart();

        while (opModeIsActive()) {
            // 4. Read gamepad inputs
            // Invert left_stick_y because pushing up returns a negative value
            double y  = -gamepad1.left_stick_y;  // Forward / Backward
            double x  =  gamepad1.left_stick_x;  // Strafe Left / Right
            double rx =  gamepad1.right_stick_x; // Rotate Left / Right

            // Optional: Multiply x by 1.1 to counteract imperfect strafing friction
            x = x * 1.1;

            // 5. Calculate motor powers and normalize so no value exceeds 1.0
            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
            double frontLeftPower  = (y + x + rx) / denominator;
            double backLeftPower   = (y - x + rx) / denominator;
            double frontRightPower = (y - x - rx) / denominator;
            double backRightPower  = (y + x - rx) / denominator;

            // 6. Send power to wheels
            frontLeftMotor.setPower(frontLeftPower);
            backLeftMotor.setPower(backLeftPower);
            frontRightMotor.setPower(frontRightPower);
            backRightMotor.setPower(backRightPower);

            // 7. Display motor powers on Driver Station for debugging
            telemetry.addData("Front Left/Right", "%.2f, %.2f", frontLeftPower, frontRightPower);
            telemetry.addData("Back Left/Right", "%.2f, %.2f", backLeftPower, backRightPower);
            telemetry.update();
        }
    }
}
