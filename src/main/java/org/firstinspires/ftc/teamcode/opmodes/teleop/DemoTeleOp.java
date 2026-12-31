package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;

@TeleOp(name = "Demo TeleOp", group = "Demo")
@Config("Demo")
public class DemoTeleOp extends RobotOpMode {
    @Override
    public void start() {
        drivetrain.setPose(Pose.zero());
    }

    @Override
    public void loop() {
        wrapLoop(() -> drivetrain.drive(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x));
    }
}
