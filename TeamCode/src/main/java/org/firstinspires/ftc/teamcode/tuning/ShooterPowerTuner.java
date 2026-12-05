package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.util.BulkReads;

@Disabled
@TeleOp(name = "Shooter Power Tuner", group = "Tuning")
public class ShooterPowerTuner extends LinearOpMode
{
    private static final double flywheelStep = 0.01;
    private static final double counterStep = 0.01;
    private static final double triggerThreshold = 0.5;

    private final boolean[] wasDown = new boolean[6];

    private boolean pressed(int index, boolean down)
    {
        boolean result = down && !wasDown[index];
        wasDown[index] = down;
        return result;
    }

    @Override
    public void runOpMode()
    {
        BulkReads.enable(hardwareMap);
        Robot robot = new Robot(hardwareMap);

        double flywheel = Shooter.shooterSpeedFraction;
        double counter = Shooter.counterRollerPower;
        boolean running = false;

        while (!isStarted() && !isStopRequested())
        {
            telemetry.addData("Shooter", robot.shooterStatus);
            telemetry.addData("Intake", robot.intakeStatus);
            telemetry.addLine("A: start / stop the flywheel and counter rollers");
            telemetry.addLine("D-pad up/down: flywheel speed (fraction of max)");
            telemetry.addLine("Bumpers: right = counter roller power up, left = down");
            telemetry.addLine("Right trigger (hold): open the gate and run the intake to feed");
            telemetry.addLine("Copy the values into shooterBaseRpm and counterRollerPower in Shooter.java");
            telemetry.addLine("In teleOp and autos the flywheel speed comes from the shotRpms table when the robot knows its distance to the hive. Until that table is tuned it uses shooterBaseRpm.");
            telemetry.update();
            idle();
        }

        while (opModeIsActive())
        {
            BulkReads.clear();
            if (robot.shooter == null)
            {
                telemetry.addLine("shooter_driver motor not found in the config");
                telemetry.update();
                continue;
            }

            if (pressed(0, gamepad1.a))
            {
                running = !running;
                if (!running)
                {
                    robot.shooter.stopShooter();
                }
            }
            if (pressed(1, gamepad1.dpad_up))
            {
                flywheel += flywheelStep;
            }
            if (pressed(2, gamepad1.dpad_down))
            {
                flywheel -= flywheelStep;
            }
            if (pressed(3, gamepad1.right_bumper))
            {
                counter += counterStep;
            }
            if (pressed(4, gamepad1.left_bumper))
            {
                counter -= counterStep;
            }
            flywheel = Math.max(0.0, Math.min(Shooter.maxSpeedFraction, flywheel));
            counter = Math.max(0.0, Math.min(1.0, counter));

            robot.shooter.setTargetFraction(flywheel);
            robot.shooter.setCounterPower(counter);

            if (running)
            {
                robot.shooter.shoot();
                robot.shooter.update();
            }

            boolean feeding = running && gamepad1.right_trigger > triggerThreshold;
            if (feeding)
            {
                if (robot.gate != null)
                {
                    robot.gate.open();
                }
                if (robot.intake != null)
                {
                    robot.intake.in();
                }
            }
            else
            {
                if (robot.gate != null)
                {
                    robot.gate.close();
                }
                if (robot.intake != null)
                {
                    robot.intake.stop();
                }
            }

            telemetry.addData("Mode", running ? "running" : "stopped");
            telemetry.addData("Feeding", feeding ? "yes" : "no");
            telemetry.addData("Flywheel speed", "%.2f of max", flywheel);
            telemetry.addData("Flywheel target", "%.0f ticks/s", robot.shooter.getTargetTicksPerSec());
            telemetry.addData("Flywheel actual", "%.0f ticks/s (%.0f rpm)", robot.shooter.getVelocityTicksPerSec(), robot.shooter.getRpm());
            telemetry.addData("Flywheel motor power", "%.2f", robot.shooter.getShooterPower());
            telemetry.addData("Counter roller power", "%.2f%s", counter, robot.shooter.hasCounterRoller() ? "" : " (no counter roller in the config)");
            telemetry.addData("Copy", "shooterBaseRpm = %.0f, counterRollerPower = %.2f", Shooter.fractionToRpm(flywheel), counter);
            telemetry.update();
        }

        robot.stopMechanisms();
    }
}
