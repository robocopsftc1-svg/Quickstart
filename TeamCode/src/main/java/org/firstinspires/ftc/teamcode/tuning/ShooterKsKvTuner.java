package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;

@Disabled
@TeleOp(name = "Shooter kS kV Tuner", group = "Tuning")
public class ShooterKsKvTuner extends LinearOpMode
{
    private static final double ksRampStep = 0.0005;
    private static final double ksRampStepS = 0.1;
    private static final double ksMovingTicksPerSec = 20.0;
    private static final double ksMaxPower = 0.3;

    private static final double[] kvPowers = {0.4, 0.6, 0.8, 1.0};
    private static final double kvSettleS = 3.0;
    private static final double kvSampleS = 1.0;

    private Shooter shooter;
    private double kS = 0.0;
    private double kV = 0.0;
    private double maxTicksPerSec = 0.0;
    private final double[] measured = new double[kvPowers.length];
    private boolean kvDone = false;
    private String message = "";

    private boolean aWasDown = false;
    private boolean bWasDown = false;
    private boolean xWasDown = false;
    private AutoTune.Result fit = null;
    private boolean quickKvShown = false;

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

        telemetry.addLine("Shooter kS kV Tuner - no balls, keep clear of the flywheel, fresh battery");
        telemetry.addLine("A: find kS. Power creeps up until the flywheel just starts to turn.");
        telemetry.addLine("B: ACCURATE kS and top speed (about 2 to 4 minutes, ends at full power). Holds 6 powers going up and 5 going down, waits for the speed to be steady each time, and fits a line. Does not need A first. Back cancels.");
        telemetry.addLine("X: quick kV (4 power steps, needs A first, less accurate).");
        telemetry.addLine("A: find kS by creeping the power up (quick).");
        telemetry.update();

        waitForStart();

        while (opModeIsActive())
        {
            boolean aDown = gamepad1.a;
            if (aDown && !aWasDown)
            {
                findKs();
            }
            aWasDown = aDown;

            boolean bDown = gamepad1.b;
            if (bDown && !bWasDown)
            {
                findAccurate();
            }
            bWasDown = bDown;

            boolean xDown = gamepad1.x;
            if (xDown && !xWasDown)
            {
                findKv();
            }
            xWasDown = xDown;

            showResults();
        }

        shooter.stopAll();
    }

    private void findAccurate()
    {
        message = "";
        kvDone = false;
        quickKvShown = false;
        fit = null;
        final ElapsedTime clock = new ElapsedTime();
        final ElapsedTime telemetryTimer = new ElapsedTime();
        AutoTune.Config cfg = new AutoTune.Config();
        cfg.settleTimeoutS = 10.0;
        cfg.restTimeoutS = 10.0;
        cfg.extraSettleS = 2.0;
        AutoTune.Plant plant = new AutoTune.Plant()
        {
            @Override
            public void setPower(double power)
            {
                shooter.setRawPower(power);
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
                if (telemetryTimer.seconds() >= 0.1)
                {
                    telemetryTimer.reset();
                    telemetry.addLine("ACCURATE kS / top speed running. Keep clear. Back cancels.");
                    telemetry.addLine(status);
                    telemetry.addData("Velocity", "%.0f ticks/s", velocity());
                    telemetry.addData("Battery", "%.2f V", battery());
                    telemetry.update();
                }
                return true;
            }
        };
        AutoTune.Result result = new AutoTune().characterizeOnly(plant, cfg);
        shooter.stopShooter();
        fit = result;
        if (result.aborted)
        {
            message = "Cancelled";
            return;
        }
        if (!result.characterized)
        {
            message = "Could not measure. See the notes below.";
            return;
        }
        kS = result.kS;
        maxTicksPerSec = result.maxTicks;
        kV = (1.0 - kS) / maxTicksPerSec;
        kvDone = true;
    }

    private void findKs()
    {
        kS = 0.0;
        message = "";
        ElapsedTime stepTimer = new ElapsedTime();
        double power = 0.0;
        boolean moved = false;

        shooter.setRawPower(power);
        while (opModeIsActive() && !moved && power <= ksMaxPower)
        {
            double velocity = shooter.getVelocityTicksPerSec();
            telemetry.addData("Finding kS", "power %.4f", power);
            telemetry.addData("Velocity", "%.0f ticks/s", velocity);
            telemetry.update();

            if (velocity > ksMovingTicksPerSec)
            {
                moved = true;
                kS = power;
            }
            else if (stepTimer.seconds() >= ksRampStepS)
            {
                stepTimer.reset();
                power += ksRampStep;
                shooter.setRawPower(power);
            }
        }

        shooter.stopShooter();
        if (!moved)
        {
            message = "kS: no movement up to power " + ksMaxPower + ". Check the encoder cable and motor.";
        }
    }

    private void findKv()
    {
        kvDone = false;
        fit = null;
        quickKvShown = true;
        message = "";
        if (kS <= 0.0)
        {
            message = "Run A first to find kS.";
            return;
        }

        for (int i = 0; i < kvPowers.length && opModeIsActive(); i++)
        {
            measured[i] = runStep(kvPowers[i], i);
        }
        shooter.stopShooter();

        if (!opModeIsActive())
        {
            return;
        }

        double top = 0.0;
        double numerator = 0.0;
        double denominator = 0.0;
        for (int i = 0; i < kvPowers.length; i++)
        {
            numerator += measured[i] * (kvPowers[i] - kS);
            denominator += measured[i] * measured[i];
            top = Math.max(top, measured[i]);
        }

        if (denominator <= 0.0 || top < ksMovingTicksPerSec)
        {
            message = "kV: no speed reading. Check the encoder cable and motor.";
            return;
        }

        kV = numerator / denominator;
        maxTicksPerSec = (1.0 - kS) / kV;
        kvDone = true;
    }

    private double runStep(double power, int index)
    {
        shooter.setRawPower(power);
        ElapsedTime timer = new ElapsedTime();
        double sum = 0.0;
        int count = 0;

        while (opModeIsActive() && timer.seconds() < kvSettleS + kvSampleS)
        {
            double velocity = shooter.getVelocityTicksPerSec();
            if (timer.seconds() >= kvSettleS)
            {
                sum += velocity;
                count++;
            }
            telemetry.addData("Finding kV", "step %d of %d at power %.2f", index + 1, kvPowers.length, power);
            telemetry.addData("Velocity", "%.0f ticks/s", velocity);
            telemetry.update();
        }

        if (count == 0)
        {
            return 0.0;
        }
        return sum / count;
    }

    private void showResults()
    {
        telemetry.addData("Battery", "%.2f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.addData("kS (power that just moves it)", "%.5f", kS);
        for (int i = 0; quickKvShown && i < kvPowers.length; i++)
        {
            telemetry.addData(String.format("Power %.2f", kvPowers[i]), "%.0f ticks/s", measured[i]);
        }
        if (kvDone)
        {
            telemetry.addData("kV (power per tick/s)", "%.7f", kV);
            telemetry.addData("defaultMaxTicksPerSec", "%.0f", maxTicksPerSec);
            telemetry.addData("Top speed", "%.0f RPM", maxTicksPerSec / Shooter.ticksPerRev * 60.0);
            telemetry.addLine("Copy kS into feedforwardKs and defaultMaxTicksPerSec into Shooter.java.");
            telemetry.addLine("Also copy the Battery voltage above (about a full battery) into nominalBatteryV.");
            telemetry.addLine("Then run Shooter kP kD Tuner.");
        }
        if (fit != null && fit.characterized)
        {
            telemetry.addData("Fit quality (R^2)", "%.4f (1.0000 is a perfect straight line)", fit.r2);
            telemetry.addData("Battery during run", "%.2f V to %.2f V", fit.batteryStart, fit.batteryEnd);
        }
        if (fit != null)
        {
            for (String warning : fit.warnings)
            {
                telemetry.addLine("CHECK: " + warning);
            }
            if (fit.characterized && fit.warnings.isEmpty())
            {
                telemetry.addLine("RESULT LOOKS GOOD");
            }
        }
        if (!message.isEmpty())
        {
            telemetry.addLine(message);
        }
        telemetry.update();
    }
}
