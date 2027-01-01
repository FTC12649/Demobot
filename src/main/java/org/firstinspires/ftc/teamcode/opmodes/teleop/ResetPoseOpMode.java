package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.opmodes.RobotOpMode;

@TeleOp
public class ResetPoseOpMode extends RobotOpMode {
    @Override
    public void start() {
        super.start();
        drivetrain.setPose(Pose.zero());
    }
}
