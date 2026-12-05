package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;

@Disabled
@TeleOp(name = "Shooter kP kD Tuner", group = "Tuning")
public class ShooterKpKdTuner extends LinearOpMode
{
    private static final double kpStep = 0.0001;
    private static final double kdStep = 0.00001;
    private static final double velocityFilter = 0.3;
    private static final double reachedFraction = 0.03;

    private final boolean[] wasDown = new boolean[9];

    private Shooter shooter;
    private double kP = Shooter.defaultFeedbackKp;
    private double kD = Shooter.defaultFeedbackKd;
    private boolean running = false;
    private double velocity = 0.0;
    private double power = 0.0;
    private double peakVelocity = 0.0;
    private double reachedS = -1.0;

    private AutoTune.Result autoResult = null;
    private final ElapsedTime autoTelemetryTimer = new ElapsedTime();

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();

    @Override
    public void runOpMode()
    {
        try
        {
            shooter = new Shooter(hardwareMap);
        }
        catch (Exception e)
        {
            telemetry.addData("Shooter", "shooter_driver motor not found in the config");
            telemetry.update();
            waitForStart();
            return;
        }

        double kS = Shooter.feedforwardKs;
        double maxTicks = Shooter.defaultMaxTicksPerSec;
        double target = Shooter.shooterSpeedFraction * maxTicks;
        double kV = 0.0;
        if (maxTicks > 0.0)
        {
            kV = (1.0 - kS) / maxTicks;
        }

        telemetry.addLine("Shooter kP kD Tuner - no balls, keep clear of the flywheel");
        if (maxTicks <= 0.0)
        {
            telemetry.addLine("First run Shooter kS kV Tuner and copy feedforwardKs and");
            telemetry.addLine("defaultMaxTicksPerSec into Shooter.java. Then come back here.");
        }
        else
        {
            telemetry.addLine("Right trigger: ACCURATE AUTO-TUNE of kP and kD (a few minutes). Measures the response time and noise, tests kP values with repeated trials and a push test, then checks several speeds. Back cancels.");
            telemetry.addLine("A: start / stop the flywheel at the shooting speed.");
            telemetry.addLine("D-pad up/down: kP. Raise it until the speed reaches the target fast.");
            telemetry.addLine("   Too high and the speed swings around the target.");
            telemetry.addLine("Bumpers: kD. Raise it if the speed overshoots the target.");
            telemetry.addLine("Copy kP into defaultFeedbackKp and kD into defaultFeedbackKd in Shooter.java when it is steady.");
        }
        telemetry.update();

        waitForStart();

        while (opModeIsActive())
        {
            if (maxTicks > 0.0)
            {
                handleButtons();
                runControl(kS, kV, target);
            }
            showTelemetry(kS, kV, maxTicks, target);
        }

        shooter.stopAll();
    }

    private boolean pressed(int index, boolean down)
    {
        boolean result = down && !wasDown[index];
        wasDown[index] = down;
        return result;
    }

    private void runAutoTune(double kS, double maxTicks)
    {
        shooter.stopShooter();
        running = false;
        power = 0.0;
        autoResult = null;
        final ElapsedTime clock = new ElapsedTime();
        autoTelemetryTimer.reset();
        double operating = Shooter.shooterSpeedFraction;
        AutoTune.Config cfg = new AutoTune.Config();
        cfg.operatingFraction = operating;
        cfg.baseFraction = 0.5 * operating;
        cfg.verifyFractions = new double[]{0.7 * operating, operating, Math.min(0.9, 1.25 * operating)};
        cfg.settleTimeoutS = 10.0;
        cfg.restTimeoutS = 10.0;
        cfg.extraSettleS = 2.0;
        AutoTune.Plant plant = new AutoTune.Plant()
        {
            @Override
            public void setPower(double p)
            {
                shooter.setRawPower(p);
            }

            @Override
            public double velocity()
            {
                return shooter.getVelocityTicksPerSec();
            }

            @Override
            public double time()
            {
                return clock.seconds();
            }

            @Override
            public double battery()
            {
                return hardwareMap.voltageSensor.iterator().next().getVoltage();
            }

            @Override
            public boolean pump(String status)
            {
                if (!opModeIsActive() || gamepad1.back)
                {
                    return false;
                }
                if (autoTelemetryTimer.seconds() >= 0.1)
                {
                    autoTelemetryTimer.reset();
                    telemetry.addLine("ACCURATE AUTO-TUNE running. Keep clear. Back cancels.");
                    telemetry.addLine(status);
                    telemetry.addData("Velocity", "%.0f ticks/s", velocity());
                    telemetry.addData("Battery", "%.2f V", battery());
                    telemetry.update();
                }
                return true;
            }
        };
        AutoTune.Result result = new AutoTune().gainsOnly(plant, cfg, kS, maxTicks);
        shooter.stopShooter();
        autoResult = result;
        if (result.tuned)
        {
            kP = result.kP;
            kD = result.kD;
        }
    }

    private void handleButtons()
    {
        if (pressed(8, gamepad1.right_trigger > 0.5) && !running)
        {
            runAutoTune(Shooter.feedforwardKs, Shooter.defaultMaxTicksPerSec);
        }
        if (pressed(0, gamepad1.a))
        {
            running = !running;
            if (running)
            {
                velocity = 0.0;
                peakVelocity = 0.0;
                reachedS = -1.0;
                runTimer.reset();
                loopTimer.reset();
            }
            else
            {
                shooter.stopShooter();
                power = 0.0;
            }
        }
        if (pressed(1, gamepad1.dpad_up))
        {
            kP += kpStep;
        }
        if (pressed(2, gamepad1.dpad_down))
        {
            kP = Math.max(0.0, kP - kpStep);
        }
        if (pressed(3, gamepad1.right_bumper))
        {
            kD += kdStep;
        }
        if (pressed(4, gamepad1.left_bumper))
        {
            kD = Math.max(0.0, kD - kdStep);
        }
    }

    private void runControl(double kS, double kV, double target)
    {
        if (!running)
        {
            return;
        }

        double dt = Math.max(loopTimer.seconds(), 0.001);
        loopTimer.reset();

        double raw = shooter.getVelocityTicksPerSec();
        double previous = velocity;
        velocity = previous + velocityFilter * (raw - previous);
        double accel = (velocity - previous) / dt;
        double error = target - velocity;

        power = kS + kV * target + kP * error - kD * accel;
        power = Math.max(0.0, Math.min(1.0, power));
        shooter.setRawPower(power);

        peakVelocity = Math.max(peakVelocity, velocity);
        if (reachedS < 0.0 && Math.abs(error) <= reachedFraction * target)
        {
            reachedS = runTimer.seconds();
        }
    }

    private void showTelemetry(double kS, double kV, double maxTicks, double target)
    {
        if (maxTicks > 0.0)
        {
            telemetry.addData("Mode", running ? "running" : "stopped");
            telemetry.addData("Battery", "%.2f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
            telemetry.addData("Target", "%.0f ticks/s", target);
            telemetry.addData("Velocity", "%.0f ticks/s", velocity);
            telemetry.addData("Error", "%.0f ticks/s", target - velocity);
            telemetry.addData("Motor power", "%.3f", power);
            if (running)
            {
                telemetry.addData("Time to reach target", reachedS < 0.0 ? "not yet" : String.format("%.2f s", reachedS));
                telemetry.addData("Overshoot", "%.1f %%", Math.max(0.0, (peakVelocity - target) / target * 100.0));
            }
            telemetry.addData("kS", "%.5f", kS);
            telemetry.addData("kV", "%.7f", kV);
            telemetry.addData("kP", "%.5f", kP);
            telemetry.addData("kD", "%.6f", kD);
            if (autoResult != null)
            {
                if (autoResult.aborted)
                {
                    telemetry.addLine("Auto-tune cancelled");
                }
                else if (autoResult.tuned)
                {
                    telemetry.addData("Response time / dead time", "%.3f s / %.3f s", autoResult.tauS, autoResult.deadS);
                    telemetry.addData("Speed noise", "%.1f ticks/s, loop %.1f ms", autoResult.noiseTicks, autoResult.loopS * 1000.0);
                    telemetry.addData("Check overshoot / error", "%.1f %% / %.1f %%", autoResult.finalOvershootPct, autoResult.finalErrorPct);
                    telemetry.addLine("Copy kP into defaultFeedbackKp and kD into defaultFeedbackKd in Shooter.java.");
                }
                for (String note : autoResult.notes)
                {
                    telemetry.addLine(note);
                }
                for (String warning : autoResult.warnings)
                {
                    telemetry.addLine("CHECK: " + warning);
                }
                if (autoResult.isTrustworthy())
                {
                    telemetry.addLine("RESULT LOOKS GOOD");
                }
            }
        }
        telemetry.update();
    }
}
