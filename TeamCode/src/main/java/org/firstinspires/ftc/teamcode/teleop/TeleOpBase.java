package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.BulkReads;

public abstract class TeleOpBase extends LinearOpMode
{
    private static final double shootButtonThreshold = 0.5;

    protected abstract boolean isBlue();

    @Override
    public void runOpMode()
    {
        BulkReads.enable(hardwareMap);
        Robot robot = new Robot(hardwareMap);
        robot.teleOpInit(gamepad1, isBlue());

        while (!isStarted() && !isStopRequested())
        {
            robot.initTelemetry(telemetry);
            idle();
        }

        robot.teleOpStart();

        while (opModeIsActive())
        {
            BulkReads.clear();
            robot.control(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x, gamepad1.left_trigger > shootButtonThreshold);
            robot.control(gamepad1.right_bumper, gamepad1.left_bumper, robot.intake);
            robot.control(gamepad1.right_trigger > shootButtonThreshold, robot.shootingCycle);
            robot.controlShotSpeed(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.b);
            robot.control(gamepad1.x, robot.pinpointPose);
            robot.toggleFieldCentric(gamepad1.y);
            robot.update(telemetry);
            telemetry.update();
        }

        robot.stopTeleOp();
    }
}