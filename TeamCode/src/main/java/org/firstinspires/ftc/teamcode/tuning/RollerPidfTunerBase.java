package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.BulkReads;
import org.firstinspires.ftc.teamcode.util.VelocityController;

public abstract class RollerPidfTunerBase extends LinearOpMode
{
    private static final double kpStep = 0.0001;
    private static final double kdStep = 0.00001;
    private static final double fractionStep = 0.05;
    private static final double moveTicksPerSec = 15.0;
    private static final double ksRampPerS = 0.15;
    private static final double ksGiveUpPower = 0.6;
    private static final double settleS = 1.0;
    private static final double measureS = 1.0;
    private static final double minDtS = 0.005;
    private static final double reachedFraction = 0.03;
    private static final double triggerThreshold = 0.5;

    private static final int phaseIdle = 0;
    private static final int phaseKs = 1;
    private static final int phaseMax = 2;
    private static final int phaseStepRest = 3;
    private static final int phaseStepRun = 4;

    private static final double stepRestTicksPerSec = 20.0;
    private static final double stepRestMaxS = 2.0;
    private static final double stepRunS = 2.5;
    private static final double stepTailS = 0.5;
    private static final double riseFraction = 0.9;
    private static final double settleBand = 0.05;

    private static final int autoOff = 0;
    private static final int autoMeasure = 1;
    private static final int autoKp = 2;
    private static final int autoKd = 3;
    private static final int autoVerify = 4;

    private static final double[] autoKpMultiples = {0.25, 0.5, 1.0, 2.0, 4.0, 8.0};
    private static final double[] autoKdMultiples = {0.0, 0.5, 1.0, 2.0, 4.0};
    private static final double autoKdUnit = 0.03;
    private static final double autoTargetFraction = 0.5;
    private static final double overshootWeight = 2.0;
    private static final double errorWeight = 3.0;
    private static final double riseWeight = 10.0;
    private static final double neverRiseCost = 40.0;
    private static final double notSettledCost = 30.0;

    protected interface Roller
    {
        void raw(double power);

        double velocity();

        boolean present();
    }

    protected static class Gains
    {
        double kS;
        double maxTicks;
        double kP;
        double kD;
        double fraction = 0.5;

        Gains(double kS, double maxTicks, double kP, double kD)
        {
            this.kS = kS;
            this.maxTicks = maxTicks;
            this.kP = kP;
            this.kD = kD;
        }
    }

    protected abstract String rollerName();

    protected abstract String fileName();

    protected abstract String constantPrefix();

    protected abstract Roller createRoller();

    protected abstract Gains startingGains();

    protected abstract double rampTimeS();

    private final boolean[] wasDown = new boolean[13];
    private final VelocityController controller = new VelocityController(0.0, 0.0, 0.0, 0.0);
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime phaseTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();

    private Roller roller;
    private Gains g;
    private double ramp;

    private int phase = phaseIdle;
    private boolean running = false;
    private double power = 0.0;
    private double velocity = 0.0;
    private double cmdFraction = 0.0;
    private double peakVelocity = 0.0;
    private double reachedS = -1.0;
    private double sum = 0.0;
    private int samples = 0;
    private String message = "";

    private boolean stepFeedforwardOnly = false;
    private double stepPeak = 0.0;
    private double stepRiseS = -1.0;
    private double stepLastOutOfBandS = 0.0;
    private double stepTailSum = 0.0;
    private int stepTailCount = 0;
    private String stepResult = "";
    private double mOvershootPct = 0.0;
    private double mErrPct = 0.0;
    private double mRiseS = -1.0;
    private boolean mSettled = false;

    private AutoTune.Result accurate = null;
    private String accurateStatus = "";
    private final ElapsedTime accurateTelemetryTimer = new ElapsedTime();

    private int autoStage = autoOff;
    private int autoIndex = 0;
    private double autoBestCost = Double.MAX_VALUE;
    private double autoBestValue = 0.0;

    private boolean pressed(int index, boolean down)
    {
        boolean result = down && !wasDown[index];
        wasDown[index] = down;
        return result;
    }

    private double approach(double current, double goal, double dt, double rampS)
    {
        if (rampS <= 0.0)
        {
            return goal;
        }
        double step = dt / rampS;
        if (current < goal)
        {
            return Math.min(goal, current + step);
        }
        return Math.max(goal, current - step);
    }

    private void stopRoller()
    {
        roller.raw(0.0);
        power = 0.0;
        cmdFraction = 0.0;
    }

    private void startMeasure()
    {
        running = false;
        phase = phaseKs;
        power = 0.0;
        message = "Measuring kS";
        phaseTimer.reset();
    }

    private void startStep(boolean feedforwardOnly)
    {
        running = false;
        stepFeedforwardOnly = feedforwardOnly;
        phase = phaseStepRest;
        phaseTimer.reset();
        stopRoller();
        message = feedforwardOnly ? "Step test (feedforward only): waiting for the roller to stop" : "Step test: waiting for the roller to stop";
    }

    private void startAuto()
    {
        autoStage = autoMeasure;
        stepResult = "";
        startMeasure();
        message = "Auto-tune: measuring kS and max speed";
    }

    private void cancelAll()
    {
        phase = phaseIdle;
        running = false;
        autoStage = autoOff;
        stopRoller();
        message = "Stopped";
    }

    private double stepCost()
    {
        double cost = mOvershootPct * overshootWeight + Math.abs(mErrPct) * errorWeight;
        if (mRiseS < 0.0)
        {
            cost += neverRiseCost;
        }
        else
        {
            cost += mRiseS * riseWeight;
        }
        if (!mSettled)
        {
            cost += notSettledCost;
        }
        return cost;
    }

    private void afterMeasure()
    {
        if (autoStage != autoMeasure)
        {
            return;
        }
        if (g.maxTicks <= 0.0)
        {
            autoStage = autoOff;
            message = "Auto-tune stopped: could not measure max speed. Check the encoder.";
            return;
        }
        g.fraction = autoTargetFraction;
        autoStage = autoKp;
        autoIndex = 0;
        autoBestCost = Double.MAX_VALUE;
        autoBestValue = autoKpMultiples[0] / g.maxTicks;
        g.kP = autoKpMultiples[0] / g.maxTicks;
        g.kD = 0.0;
        startStep(false);
    }

    private void afterStep()
    {
        if (autoStage == autoKp)
        {
            double cost = stepCost();
            if (cost < autoBestCost)
            {
                autoBestCost = cost;
                autoBestValue = g.kP;
            }
            autoIndex++;
            if (autoIndex < autoKpMultiples.length)
            {
                g.kP = autoKpMultiples[autoIndex] / g.maxTicks;
                g.kD = 0.0;
                startStep(false);
                return;
            }
            g.kP = autoBestValue;
            autoStage = autoKd;
            autoIndex = 0;
            autoBestCost = Double.MAX_VALUE;
            autoBestValue = 0.0;
            g.kD = autoKdMultiples[0] * autoKdUnit / g.maxTicks;
            startStep(false);
            return;
        }
        if (autoStage == autoKd)
        {
            double cost = stepCost();
            if (cost < autoBestCost)
            {
                autoBestCost = cost;
                autoBestValue = g.kD;
            }
            autoIndex++;
            if (autoIndex < autoKdMultiples.length)
            {
                g.kD = autoKdMultiples[autoIndex] * autoKdUnit / g.maxTicks;
                startStep(false);
                return;
            }
            g.kD = autoBestValue;
            autoStage = autoVerify;
            startStep(false);
            return;
        }
        if (autoStage == autoVerify)
        {
            autoStage = autoOff;
            message = "Auto-tune done. Copy the values below. Press Y to run another step test, or tweak kP and kD by hand.";
        }
    }

    private void runAccurateAutoTune()
    {
        stopRoller();
        running = false;
        autoStage = autoOff;
        stepResult = "";
        accurate = null;
        accurateTelemetryTimer.reset();
        final ElapsedTime clock = new ElapsedTime();
        AutoTune.Config cfg = new AutoTune.Config();
        cfg.operatingFraction = autoTargetFraction;
        AutoTune.Plant plant = new AutoTune.Plant()
        {
            @Override
            public void setPower(double power)
            {
                roller.raw(power);
            }

            @Override
            public double velocity()
            {
                return velocity;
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
                BulkReads.clear();
                if (!opModeIsActive() || gamepad1.back)
                {
                    return false;
                }
                velocity = roller.velocity();
                if (accurateTelemetryTimer.seconds() >= 0.1)
                {
                    accurateTelemetryTimer.reset();
                    telemetry.addData("Mechanism", rollerName());
                    telemetry.addLine("ACCURATE AUTO-TUNE running. Keep clear. Back cancels.");
                    telemetry.addLine(status);
                    telemetry.addData("Velocity", "%.0f ticks/s", velocity);
                    telemetry.addData("Battery", "%.2f V", battery());
                    telemetry.update();
                }
                return true;
            }
        };
        AutoTune.Result result = new AutoTune().run(plant, cfg);
        stopRoller();
        accurate = result;
        if (result.aborted)
        {
            message = "Accurate auto-tune cancelled";
            return;
        }
        if (!result.characterized)
        {
            message = "Accurate auto-tune could not measure the roller. See the notes below.";
            return;
        }
        g.kS = result.kS;
        g.maxTicks = result.maxTicks;
        g.fraction = autoTargetFraction;
        if (result.tuned)
        {
            g.kP = result.kP;
            g.kD = result.kD;
            message = result.isTrustworthy() ? "Accurate auto-tune done. Copy the values below." : "Accurate auto-tune done, but check the notes below before trusting it.";
        }
        else
        {
            message = "kS and max speed measured, but kP and kD could not be verified. See the notes below.";
        }
    }

    private void addAccurateReport(AutoTune.Result result)
    {
        if (result.characterized)
        {
            telemetry.addData("Fit quality (R^2)", "%.4f", result.r2);
            telemetry.addData("Response time / dead time", "%.3f s / %.3f s", result.tauS, result.deadS);
            telemetry.addData("Speed noise", "%.1f ticks/s, loop %.1f ms", result.noiseTicks, result.loopS * 1000.0);
            telemetry.addData("Check overshoot / error", "%.1f %% / %.1f %%", result.finalOvershootPct, result.finalErrorPct);
        }
        for (String note : result.notes)
        {
            telemetry.addLine(note);
        }
        for (String warning : result.warnings)
        {
            telemetry.addLine("CHECK: " + warning);
        }
        if (result.isTrustworthy())
        {
            telemetry.addLine("RESULT LOOKS GOOD");
        }
    }

    private String autoStatus()
    {
        if (autoStage == autoMeasure)
        {
            return "Auto-tune: measuring kS and max speed";
        }
        if (autoStage == autoKp)
        {
            return String.format("Auto-tune: kP sweep %d of %d", autoIndex + 1, autoKpMultiples.length);
        }
        if (autoStage == autoKd)
        {
            return String.format("Auto-tune: kD sweep %d of %d", autoIndex + 1, autoKdMultiples.length);
        }
        if (autoStage == autoVerify)
        {
            return "Auto-tune: checking the final values";
        }
        return "";
    }

    @Override
    public void runOpMode()
    {
        BulkReads.enable(hardwareMap);

        roller = createRoller();
        g = startingGains();
        ramp = rampTimeS();

        while (!isStarted() && !isStopRequested())
        {
            telemetry.addLine(rollerName() + " PIDF Tuner - no balls, keep clear of the rollers");
            telemetry.addLine("Right trigger: ACCURATE AUTO-TUNE (about 2 minutes). Measures kS and max speed from a speed ladder, measures the response time and sensor noise, then tests kP and kD with repeated trials and a push test. Fresh battery, nothing touching the rollers. Back cancels. Copy the values it prints.");
            telemetry.addLine("Left trigger: quick auto-tune (about 40 seconds, one trial per value, less accurate)");
            telemetry.addLine("Or tune by hand:");
            telemetry.addLine("X: measure kS and max speed");
            telemetry.addLine("Y: step test with your kP and kD (rise time, overshoot, settle time, error)");
            telemetry.addLine("B: step test with feedforward only (kP and kD at 0)");
            telemetry.addLine("A: start / stop closed-loop at the target speed");
            telemetry.addLine("D-pad left/right: target speed.  D-pad up/down: kP.  Bumpers: kD");
            telemetry.addLine("Back: stop everything");
            telemetry.addLine("The roller needs an encoder plugged in. If velocity reads 0 there is none.");
            telemetry.update();
            idle();
        }

        while (opModeIsActive())
        {
            BulkReads.clear();
            if (roller == null || !roller.present())
            {
                telemetry.addData("Mechanism", rollerName());
                telemetry.addLine("Not found in the config.");
                telemetry.update();
                continue;
            }

            velocity = roller.velocity();
            double dt = loopTimer.seconds();
            loopTimer.reset();

            boolean xPressed = pressed(0, gamepad1.x);
            boolean aPressed = pressed(1, gamepad1.a);
            boolean upPressed = pressed(2, gamepad1.dpad_up);
            boolean downPressed = pressed(3, gamepad1.dpad_down);
            boolean rbPressed = pressed(4, gamepad1.right_bumper);
            boolean lbPressed = pressed(5, gamepad1.left_bumper);
            boolean rightPressed = pressed(6, gamepad1.dpad_right);
            boolean leftPressed = pressed(7, gamepad1.dpad_left);
            boolean backPressed = pressed(8, gamepad1.back);
            boolean yPressed = pressed(9, gamepad1.y);
            boolean bPressed = pressed(10, gamepad1.b);
            boolean accuratePressed = pressed(11, gamepad1.right_trigger > triggerThreshold);
            boolean autoPressed = pressed(12, gamepad1.left_trigger > triggerThreshold);
            boolean gainChanged = false;

            if (backPressed)
            {
                cancelAll();
            }
            if (phase == phaseIdle)
            {
                if (accuratePressed)
                {
                    runAccurateAutoTune();
                }
                else if (autoPressed)
                {
                    startAuto();
                }
                else if (xPressed)
                {
                    autoStage = autoOff;
                    startMeasure();
                }
                else if (yPressed || bPressed)
                {
                    if (g.maxTicks <= 0.0)
                    {
                        message = "Press X first to measure max speed";
                    }
                    else
                    {
                        stepResult = "";
                        startStep(bPressed);
                    }
                }
                else if (aPressed)
                {
                    running = !running;
                    if (running)
                    {
                        cmdFraction = 0.0;
                        controller.reset();
                        peakVelocity = 0.0;
                        reachedS = -1.0;
                        runTimer.reset();
                        message = g.maxTicks > 0.0 ? "" : "Press X first to measure max speed";
                    }
                    else
                    {
                        stopRoller();
                    }
                }
            }
            if (upPressed)
            {
                g.kP += kpStep;
                gainChanged = true;
            }
            if (downPressed)
            {
                g.kP = Math.max(0.0, g.kP - kpStep);
                gainChanged = true;
            }
            if (rbPressed)
            {
                g.kD += kdStep;
                gainChanged = true;
            }
            if (lbPressed)
            {
                g.kD = Math.max(0.0, g.kD - kdStep);
                gainChanged = true;
            }
            if (rightPressed)
            {
                g.fraction = Math.min(1.0, g.fraction + fractionStep);
                gainChanged = true;
            }
            if (leftPressed)
            {
                g.fraction = Math.max(0.05, g.fraction - fractionStep);
                gainChanged = true;
            }
            if (gainChanged && running)
            {
                peakVelocity = 0.0;
                reachedS = -1.0;
                runTimer.reset();
            }

            if (phase == phaseStepRest)
            {
                roller.raw(0.0);
                if (Math.abs(velocity) < stepRestTicksPerSec || phaseTimer.seconds() >= stepRestMaxS)
                {
                    phase = phaseStepRun;
                    phaseTimer.reset();
                    controller.reset();
                    cmdFraction = 0.0;
                    stepPeak = 0.0;
                    stepRiseS = -1.0;
                    stepLastOutOfBandS = 0.0;
                    stepTailSum = 0.0;
                    stepTailCount = 0;
                    message = stepFeedforwardOnly ? "Step test (feedforward only) running" : "Step test running";
                }
            }
            else if (phase == phaseStepRun)
            {
                double finalTarget = g.fraction * g.maxTicks;
                double t = phaseTimer.seconds();
                if (dt >= minDtS)
                {
                    cmdFraction = approach(cmdFraction, g.fraction, dt, ramp);
                    if (stepFeedforwardOnly)
                    {
                        controller.setGains(g.kS, g.maxTicks, 0.0, 0.0);
                    }
                    else
                    {
                        controller.setGains(g.kS, g.maxTicks, g.kP, g.kD);
                    }
                    power = controller.calculate(cmdFraction * g.maxTicks, velocity, dt);
                    roller.raw(power);

                    double f = controller.getFilteredVelocity();
                    stepPeak = Math.max(stepPeak, f);
                    if (stepRiseS < 0.0 && f >= riseFraction * finalTarget)
                    {
                        stepRiseS = t;
                    }
                    if (Math.abs(f - finalTarget) > settleBand * finalTarget)
                    {
                        stepLastOutOfBandS = t;
                    }
                    if (t >= stepRunS - stepTailS)
                    {
                        stepTailSum += f;
                        stepTailCount++;
                    }
                }
                if (t >= stepRunS)
                {
                    stopRoller();
                    phase = phaseIdle;
                    double steady = stepTailCount > 0 ? stepTailSum / stepTailCount : 0.0;
                    mOvershootPct = finalTarget > 0.0 ? Math.max(0.0, (stepPeak - finalTarget) / finalTarget * 100.0) : 0.0;
                    double errorTicks = steady - finalTarget;
                    mErrPct = finalTarget > 0.0 ? errorTicks / finalTarget * 100.0 : 0.0;
                    mRiseS = stepRiseS;
                    mSettled = stepLastOutOfBandS < stepRunS - stepTailS;
                    String rise = mRiseS < 0.0 ? "never reached 90%" : String.format("%.2f s to 90%%", mRiseS);
                    String settle = mSettled ? String.format("settled in %.2f s", stepLastOutOfBandS) : "did not settle within 5%";
                    stepResult = String.format("%s: rise %s, overshoot %.1f%%, %s, steady speed %.0f (%+.0f ticks/s, %+.1f%% from target)",
                            stepFeedforwardOnly ? "FEEDFORWARD ONLY" : "WITH kP/kD", rise, mOvershootPct, settle, steady, errorTicks, mErrPct);
                    message = "Step test done";
                    afterStep();
                }
            }
            else if (phase == phaseKs)
            {
                power += ksRampPerS * dt;
                roller.raw(power);
                if (Math.abs(velocity) > moveTicksPerSec)
                {
                    g.kS = power;
                    phase = phaseMax;
                    phaseTimer.reset();
                    sum = 0.0;
                    samples = 0;
                    message = "Measuring max speed";
                }
                else if (power >= ksGiveUpPower)
                {
                    stopRoller();
                    phase = phaseIdle;
                    autoStage = autoOff;
                    message = "No movement seen. Check the encoder is plugged in and the motor runs.";
                }
            }
            else if (phase == phaseMax)
            {
                power = 1.0;
                roller.raw(1.0);
                if (phaseTimer.seconds() >= settleS)
                {
                    sum += velocity;
                    samples++;
                }
                if (phaseTimer.seconds() >= settleS + measureS)
                {
                    stopRoller();
                    phase = phaseIdle;
                    double measured = samples > 0 ? sum / samples : 0.0;
                    if (measured > 0.0)
                    {
                        g.maxTicks = measured;
                        message = "Done. Max speed measured.";
                    }
                    else
                    {
                        message = "Max speed read zero or negative. The encoder may be reversed or missing.";
                    }
                    afterMeasure();
                }
            }
            else if (running && g.maxTicks > 0.0 && dt >= minDtS)
            {
                controller.setGains(g.kS, g.maxTicks, g.kP, g.kD);
                double target = g.fraction * g.maxTicks;
                cmdFraction = approach(cmdFraction, g.fraction, dt, ramp);
                power = controller.calculate(cmdFraction * g.maxTicks, velocity, dt);
                roller.raw(power);
                peakVelocity = Math.max(peakVelocity, controller.getFilteredVelocity());
                if (reachedS < 0.0 && Math.abs(target - controller.getFilteredVelocity()) <= reachedFraction * target)
                {
                    reachedS = runTimer.seconds();
                }
            }

            showTelemetry();
        }

        if (roller != null && roller.present())
        {
            roller.raw(0.0);
        }
    }

    private void showTelemetry()
    {
        double target = g.fraction * g.maxTicks;
        String mode = "stopped";
        if (phase == phaseKs)
        {
            mode = "measuring kS";
        }
        else if (phase == phaseMax)
        {
            mode = "measuring max speed";
        }
        else if (phase == phaseStepRest)
        {
            mode = "step test: waiting for rest";
        }
        else if (phase == phaseStepRun)
        {
            mode = stepFeedforwardOnly ? "step test: feedforward only" : "step test";
        }
        else if (running)
        {
            mode = "closed-loop";
        }
        telemetry.addData("Mechanism", rollerName());
        telemetry.addData("Mode", mode);
        if (autoStage != autoOff)
        {
            telemetry.addLine(autoStatus());
        }
        if (!message.isEmpty())
        {
            telemetry.addLine(message);
        }
        telemetry.addData("Battery", "%.2f V", hardwareMap.voltageSensor.iterator().next().getVoltage());
        telemetry.addData("Target", "%.0f ticks/s (%.0f%% of max)", target, g.fraction * 100.0);
        telemetry.addData("Velocity", "%.0f ticks/s", velocity);
        telemetry.addData("Error", "%.0f ticks/s", target - velocity);
        telemetry.addData("Motor power", "%.3f", power);
        if (running && reachedS >= 0.0)
        {
            telemetry.addData("Time to reach target", "%.2f s", reachedS);
        }
        if (running && target > 0.0)
        {
            telemetry.addData("Overshoot", "%.1f %%", Math.max(0.0, (peakVelocity - target) / target * 100.0));
        }
        if (!stepResult.isEmpty())
        {
            telemetry.addLine(stepResult);
        }
        if (accurate != null)
        {
            addAccurateReport(accurate);
        }
        telemetry.addData("kS", "%.4f", g.kS);
        telemetry.addData("Max speed", "%.0f ticks/s", g.maxTicks);
        telemetry.addData("kP", "%.5f", g.kP);
        telemetry.addData("kD", "%.6f", g.kD);
        telemetry.addLine("Copy into " + fileName() + ":");
        telemetry.addLine(String.format("%s_KS = %.4f", constantPrefix(), g.kS));
        telemetry.addLine(String.format("%s_MAX_TICKS_PER_SEC = %.0f", constantPrefix(), g.maxTicks));
        telemetry.addLine(String.format("%s_KP = %.5f", constantPrefix(), g.kP));
        telemetry.addLine(String.format("%s_KD = %.6f", constantPrefix(), g.kD));
        telemetry.update();
    }
}
