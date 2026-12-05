package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.util.VelocityController;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class AutoTune
{
    public interface Plant
    {
        void setPower(double power);

        double velocity();

        double time();

        double battery();

        boolean pump(String status);
    }

    public static class Config
    {
        public double[] ladder = {0.3, 0.45, 0.6, 0.75, 0.9, 1.0};
        public double settleTimeoutS = 4.0;
        public double restTimeoutS = 3.0;
        public double restTicksPerSec = 20.0;
        public double moveTicksPerSec = 30.0;
        public double baseFraction = 0.0;
        public double operatingFraction = 0.5;
        public int trialsPerCandidate = 2;
        public double[] verifyFractions = {0.3, 0.6, 0.85};
        public double extraSettleS = 0.3;
        public double controlPeriodS = 0.01;
    }

    public static class Result
    {
        public double kS;
        public double maxTicks;
        public double kP;
        public double kD;
        public double r2;
        public double tauS;
        public double deadS;
        public double noiseTicks;
        public double loopS;
        public double batteryStart;
        public double batteryEnd;
        public double finalOvershootPct;
        public double finalErrorPct;
        public boolean characterized = false;
        public boolean tuned = false;
        public boolean aborted = false;
        public final List<String> warnings = new ArrayList<>();
        public final List<String> notes = new ArrayList<>();

        public boolean isTrustworthy()
        {
            return characterized && tuned && warnings.isEmpty();
        }
    }

    private static class Abort extends RuntimeException
    {
    }

    private static class Trial
    {
        double rise = -1.0;
        double overshootPct;
        double errorPct;
        boolean settled;
        double settleS;
        double jitter;
        double dipPct;
        double recoverS;
        double cost;
    }

    private static final double windowS = 0.5;
    private static final double steadyDrift = 0.004;
    private static final double minSettleS = 0.4;
    private static final double measureS = 1.0;
    private static final double filter = 0.3;
    private static final double noisePowerBudget = 0.03;
    private static final double loopGainMax = 6.0;
    private static final double[] kpFractions = {0.1, 0.2, 0.35, 0.6, 1.0};
    private static final double[] kdSeconds = {0.02, 0.05};
    private static final double costMarginAbs = 1.5;
    private static final double costMarginRel = 0.1;
    private static final double kdMinGainAbs = 3.0;
    private static final double kdMinGainRel = 0.15;
    private static final double overshootWeight = 2.0;
    private static final double errorWeight = 3.0;
    private static final double riseWeight = 10.0;
    private static final double jitterWeight = 100.0;
    private static final double neverRiseCost = 40.0;
    private static final double notSettledCost = 30.0;
    private static final double riseFraction = 0.9;
    private static final double settleBand = 0.05;
    private static final double tailS = 0.5;
    private static final double verifyMaxOvershootPct = 15.0;
    private static final double verifyMaxErrorPct = 3.0;
    private static final double verifyUnstableOvershootPct = 25.0;
    private static final double disturbancePower = 0.10;
    private static final double disturbanceS = 0.4;
    private static final double dipWeight = 0.3;
    private static final double recoverWeight = 5.0;
    private static final double kpSafety = 0.75;
    private static final double maxFitResidualPower = 0.02;
    private static final int maxKpReductions = 3;
    private static final double kpReduction = 0.7;

    private double lastTime = Double.NaN;
    private double sumDt = 0.0;
    private int countDt = 0;

    public Result run(Plant plant, Config cfg)
    {
        Result r = new Result();
        try
        {
            characterize(plant, cfg, r);
            if (r.characterized)
            {
                tuneGains(plant, cfg, r);
            }
        }
        catch (Abort a)
        {
            r.aborted = true;
        }
        plant.setPower(0.0);
        return r;
    }

    public Result characterizeOnly(Plant plant, Config cfg)
    {
        Result r = new Result();
        try
        {
            characterize(plant, cfg, r);
        }
        catch (Abort a)
        {
            r.aborted = true;
        }
        plant.setPower(0.0);
        return r;
    }

    public Result gainsOnly(Plant plant, Config cfg, double kS, double maxTicks)
    {
        Result r = new Result();
        r.kS = kS;
        r.maxTicks = maxTicks;
        r.characterized = maxTicks > 0.0;
        try
        {
            if (r.characterized)
            {
                r.batteryStart = plant.battery();
                tuneGains(plant, cfg, r);
            }
        }
        catch (Abort a)
        {
            r.aborted = true;
        }
        plant.setPower(0.0);
        return r;
    }

    private void characterize(Plant plant, Config cfg, Result r)
    {
        r.batteryStart = plant.battery();
        List<double[]> points = new ArrayList<>();
        int rungs = cfg.ladder.length;
        int total = rungs * 2 - 1;
        int done = 0;
        boolean unsteady = false;

        for (int i = 0; i < total; i++)
        {
            int index = i < rungs ? i : total - 1 - i;
            double power = cfg.ladder[index];
            done++;
            double[] m = holdAndMeasure(plant, cfg, power, cfg.settleTimeoutS,
                    String.format("Speed ladder %d of %d (power %.2f)", done, total, power));
            if (m[2] < 0.5)
            {
                unsteady = true;
            }
            points.add(new double[]{power, m[0], m[1], i < rungs ? 0.0 : 1.0});
        }
        plant.setPower(0.0);
        r.batteryEnd = plant.battery();

        List<double[]> moving = new ArrayList<>();
        for (double[] p : points)
        {
            if (p[1] >= cfg.moveTicksPerSec)
            {
                moving.add(p);
            }
        }
        if (moving.size() < 4)
        {
            r.warnings.add("Not enough speed points moved. Check the encoder and that the motor runs.");
            return;
        }

        double[] x = new double[moving.size()];
        double[] y = new double[moving.size()];
        for (int i = 0; i < x.length; i++)
        {
            x[i] = moving.get(i)[1];
            y[i] = moving.get(i)[0];
        }
        double[] fit = TunerMath.fitLine(x, y);
        double intercept = fit[0];
        double slope = fit[1];
        r.r2 = fit[2];

        double kS = intercept;
        if (kS < 0.0 || kS > 0.4)
        {
            kS = Math.max(0.0, Math.min(0.4, kS));
            r.warnings.add(String.format("The line fit gave kS %.3f, outside 0 to 0.4, so kS was limited to %.3f.", intercept, kS));
            slope = TunerMath.slopeThroughPoint(x, y, kS);
        }
        if (slope <= 0.0)
        {
            r.warnings.add("Speed did not rise with power. Check the encoder direction.");
            return;
        }
        r.kS = kS;
        r.maxTicks = (1.0 - kS) / slope;
        r.characterized = true;

        if (r.r2 < 0.99)
        {
            r.warnings.add(String.format("The speed-vs-power line fit is poor (R^2 %.3f). The motor may be nonlinear, slipping, or the battery sagged.", r.r2));
        }
        double worstResidual = 0.0;
        for (int i = 0; i < x.length; i++)
        {
            worstResidual = Math.max(worstResidual, Math.abs(y[i] - (r.kS + x[i] * (1.0 - r.kS) / r.maxTicks)));
        }
        if (worstResidual > maxFitResidualPower)
        {
            r.warnings.add(String.format("Some speeds were %.3f power away from the straight line. The motor is not quite linear, so the kS and top speed are a compromise.", worstResidual));
        }
        if (unsteady)
        {
            r.warnings.add("At least one speed never became steady. Raise the settle timeout or check for slipping.");
        }
        if (r.batteryStart - r.batteryEnd > 0.6)
        {
            r.warnings.add(String.format("Battery fell %.2f V during the run. Use a fuller battery.", r.batteryStart - r.batteryEnd));
        }
        if (r.batteryStart < 12.2)
        {
            r.warnings.add(String.format("Battery is only %.2f V. Tune with a fully charged battery.", r.batteryStart));
        }

        double worst = 0.0;
        for (double[] up : points)
        {
            if (up[3] > 0.5 || up[1] < cfg.moveTicksPerSec)
            {
                continue;
            }
            for (double[] down : points)
            {
                if (down[3] > 0.5 && Math.abs(down[0] - up[0]) < 1e-9 && down[1] > 0.0)
                {
                    worst = Math.max(worst, Math.abs(down[1] - up[1]) / up[1]);
                }
            }
        }
        if (worst > 0.05)
        {
            r.warnings.add(String.format("Speed differed %.0f%% between going up and going down at the same power. Check for slipping or heating.", worst * 100.0));
        }
    }

    private void tuneGains(Plant plant, Config cfg, Result r)
    {
        double powerOp = r.kS + (1.0 - r.kS) * cfg.operatingFraction;
        double powerBase = cfg.baseFraction > 0.0 ? r.kS + (1.0 - r.kS) * cfg.baseFraction : 0.0;

        double[] taus = new double[3];
        double[] deads = new double[3];
        double[] noises = new double[3];
        int good = 0;
        for (int i = 0; i < 3; i++)
        {
            double[] s = responseStep(plant, cfg, r, powerBase, powerOp, i + 1);
            if (s != null)
            {
                taus[good] = s[0];
                deads[good] = s[1];
                noises[good] = s[2];
                good++;
            }
        }
        if (good == 0)
        {
            r.warnings.add("Could not measure the response time. The speed barely changed in the step test.");
            return;
        }
        r.tauS = TunerMath.median(Arrays.copyOf(taus, good));
        r.deadS = TunerMath.median(Arrays.copyOf(deads, good));
        r.noiseTicks = TunerMath.median(Arrays.copyOf(noises, good));
        r.loopS = Math.max(cfg.controlPeriodS, countDt > 0 ? sumDt / countDt : 0.01);

        double[] spread = Arrays.copyOf(taus, good);
        if (good >= 2 && TunerMath.spreadFraction(spread) > 0.25)
        {
            r.warnings.add("The measured response time varied a lot between steps. Results may be less accurate. Run it again.");
        }

        double plantGain = r.maxTicks / (1.0 - r.kS);
        double filterLag = r.loopS * (1.0 - filter) / filter;
        double thetaTotal = r.deadS + filterLag + r.loopS;
        double kpZiegler = r.tauS / (plantGain * thetaTotal);
        double filteredNoise = r.noiseTicks * Math.sqrt(filter / (2.0 - filter));
        double kpNoise = filteredNoise > 0.0 ? noisePowerBudget / filteredNoise : Double.MAX_VALUE;
        double kpLoop = loopGainMax / plantGain;
        double kpMax = Math.min(1.2 * kpZiegler, Math.min(kpNoise, kpLoop));
        r.notes.add(String.format("kP limit %.5f (stability %.5f, noise %.5f, loop gain %.5f)", kpMax, 1.2 * kpZiegler, kpNoise, kpLoop));

        double[] medianCosts = new double[kpFractions.length];
        for (int i = 0; i < kpFractions.length; i++)
        {
            double kp = kpMax * kpFractions[i];
            medianCosts[i] = medianTrialCost(plant, cfg, r, kp, 0.0, String.format("kP candidate %d of %d", i + 1, kpFractions.length));
        }
        StringBuilder sweep = new StringBuilder("kP sweep (lower cost is better):");
        for (int i = 0; i < medianCosts.length; i++)
        {
            sweep.append(String.format(" %.5f=%.1f", kpMax * kpFractions[i], medianCosts[i]));
        }
        r.notes.add(sweep.toString());
        double best = Double.MAX_VALUE;
        for (double c : medianCosts)
        {
            best = Math.min(best, c);
        }
        double margin = Math.max(costMarginAbs, costMarginRel * best);
        int chosen = 0;
        for (int i = 0; i < medianCosts.length; i++)
        {
            if (medianCosts[i] <= best + margin)
            {
                chosen = i;
            }
        }
        r.kP = kpMax * kpFractions[chosen] * kpSafety;
        r.kD = 0.0;
        double baseCost = medianCosts[chosen];

        double bestKdCost = baseCost;
        double bestKd = 0.0;
        for (int i = 0; i < kdSeconds.length; i++)
        {
            double kd = r.kP * kdSeconds[i];
            double cost = medianTrialCost(plant, cfg, r, r.kP, kd, String.format("kD candidate %d of %d", i + 1, kdSeconds.length));
            if (cost < bestKdCost)
            {
                bestKdCost = cost;
                bestKd = kd;
            }
        }
        if (bestKd > 0.0 && baseCost - bestKdCost > Math.max(kdMinGainAbs, kdMinGainRel * baseCost))
        {
            r.kD = bestKd;
        }

        boolean verified = false;
        for (int attempt = 0; attempt <= maxKpReductions && !verified; attempt++)
        {
            boolean unstable = false;
            double worstOvershoot = 0.0;
            double worstError = 0.0;
            for (int i = 0; i < cfg.verifyFractions.length; i++)
            {
                Trial t = trial(plant, cfg, r, r.kP, r.kD, cfg.verifyFractions[i],
                        String.format("Check %d of %d at %.0f%% speed", i + 1, cfg.verifyFractions.length, cfg.verifyFractions[i] * 100.0));
                worstOvershoot = Math.max(worstOvershoot, t.overshootPct);
                worstError = Math.max(worstError, Math.abs(t.errorPct));
                if (!t.settled || t.overshootPct > verifyUnstableOvershootPct)
                {
                    unstable = true;
                    break;
                }
            }
            r.finalOvershootPct = worstOvershoot;
            r.finalErrorPct = worstError;
            if (unstable && attempt < maxKpReductions)
            {
                r.kP *= kpReduction;
                r.kD *= kpReduction;
                r.notes.add(String.format("Check was unstable, lowered kP to %.5f", r.kP));
                continue;
            }
            verified = !unstable;
            if (unstable)
            {
                r.warnings.add("The check still showed an unstable or unsettled response after lowering kP three times.");
            }
        }
        if (verified)
        {
            if (r.finalOvershootPct > verifyMaxOvershootPct)
            {
                r.warnings.add(String.format("Overshoot in the check was %.0f%%.", r.finalOvershootPct));
            }
            if (r.finalErrorPct > verifyMaxErrorPct)
            {
                r.warnings.add(String.format("Steady error in the check was %.1f%% of target. The kS/top speed numbers may be off for that speed.", r.finalErrorPct));
            }
        }
        r.batteryEnd = plant.battery();
        if (r.batteryStart - r.batteryEnd > 0.8)
        {
            r.warnings.add(String.format("Battery fell %.2f V over the whole run. Use a fuller battery.", r.batteryStart - r.batteryEnd));
        }
        r.tuned = verified;
    }

    private double medianTrialCost(Plant plant, Config cfg, Result r, double kp, double kd, String label)
    {
        double[] costs = new double[cfg.trialsPerCandidate];
        for (int i = 0; i < costs.length; i++)
        {
            costs[i] = trial(plant, cfg, r, kp, kd, cfg.operatingFraction, String.format("%s, trial %d", label, i + 1), true).cost;
        }
        return TunerMath.median(costs);
    }

    private double trialLengthS(Result r)
    {
        double tau = r.tauS > 0.0 ? r.tauS : 0.3;
        return Math.max(2.0, Math.min(8.0, 8.0 * tau + 1.0));
    }

    private double settleAtBase(Plant plant, Config cfg, Result r, double powerBase, String status)
    {
        if (powerBase <= 0.0)
        {
            plant.setPower(0.0);
            double start = Double.NaN;
            while (true)
            {
                read(plant, status + " (waiting for rest)");
                double t = plant.time();
                if (Double.isNaN(start))
                {
                    start = t;
                }
                if (Math.abs(plant.velocity()) < cfg.restTicksPerSec || t - start >= cfg.restTimeoutS)
                {
                    return plant.velocity();
                }
            }
        }
        double[] m = holdAndMeasure(plant, cfg, powerBase, cfg.settleTimeoutS + cfg.restTimeoutS, status + " (settling at base speed)");
        return m[0];
    }

    private double[] responseStep(Plant plant, Config cfg, Result r, double powerBase, double powerOp, int index)
    {
        String status = String.format("Response step %d of 3", index);
        double v0 = settleAtBase(plant, cfg, r, powerBase, status);

        List<Double> times = new ArrayList<>();
        List<Double> speeds = new ArrayList<>();
        double tStep = Double.isNaN(lastTime) ? plant.time() : lastTime;
        plant.setPower(powerOp);
        SteadyDetector detector = new SteadyDetector();
        double finalMean = 0.0;
        double finalStd = 0.0;
        while (true)
        {
            read(plant, status);
            double t = plant.time();
            double v = plant.velocity();
            times.add(t - tStep);
            speeds.add(v);
            detector.add(t, v);
            double elapsed = t - tStep;
            if (elapsed >= minSettleS && detector.isSteady())
            {
                waitExtra(plant, cfg.extraSettleS, status);
                double[] m = measureWindow(plant, status);
                finalMean = m[0];
                finalStd = m[1];
                break;
            }
            if (elapsed >= cfg.settleTimeoutS + cfg.restTimeoutS)
            {
                finalMean = detector.mean();
                finalStd = detector.residualStd();
                break;
            }
        }

        double change = finalMean - v0;
        if (change < 8.0 * Math.max(finalStd, 1.0))
        {
            return null;
        }
        double[] smoothed = new double[speeds.size()];
        for (int i = 0; i < smoothed.length; i++)
        {
            double sum = 0.0;
            int n = 0;
            for (int j = Math.max(0, i - 1); j <= Math.min(smoothed.length - 1, i + 1); j++)
            {
                sum += speeds.get(j);
                n++;
            }
            smoothed[i] = sum / n;
        }
        double t28 = crossing(times, smoothed, v0 + 0.283 * change);
        double t63 = crossing(times, smoothed, v0 + 0.632 * change);
        if (t28 < 0.0 || t63 < 0.0)
        {
            return null;
        }
        double tau = Math.max(1.5 * (t63 - t28), 0.005);
        double dead = Math.max(0.0, t63 - tau);
        return new double[]{tau, dead, finalStd};
    }

    private double crossing(List<Double> times, double[] values, double level)
    {
        for (int i = 1; i < values.length; i++)
        {
            if (values[i] >= level && values[i - 1] < level)
            {
                double span = values[i] - values[i - 1];
                double frac = span > 0.0 ? (level - values[i - 1]) / span : 0.0;
                return times.get(i - 1) + frac * (times.get(i) - times.get(i - 1));
            }
        }
        return -1.0;
    }

    private Trial trial(Plant plant, Config cfg, Result r, double kp, double kd, double fraction, String status)
    {
        return trial(plant, cfg, r, kp, kd, fraction, status, false);
    }

    private Trial trial(Plant plant, Config cfg, Result r, double kp, double kd, double fraction, String status, boolean disturb)
    {
        double powerBase = cfg.baseFraction > 0.0 ? r.kS + (1.0 - r.kS) * cfg.baseFraction : 0.0;
        double v0 = settleAtBase(plant, cfg, r, powerBase, status);

        VelocityController controller = new VelocityController(r.kS, r.maxTicks, kp, kd);
        controller.reset();
        double target = fraction * r.maxTicks;
        double runS = trialLengthS(r);
        double recoverS = Math.max(1.5, Math.min(4.0, 5.0 * r.tauS));
        double endS = disturb ? runS + disturbanceS + recoverS : runS;
        double step = target - v0;

        List<Double> times = new ArrayList<>();
        List<Double> filtered = new ArrayList<>();
        List<Double> powers = new ArrayList<>();
        double start = Double.NaN;
        double sinceControl = 0.0;
        double heldPower = 0.0;
        boolean firstControl = true;
        while (true)
        {
            read(plant, status);
            double t = plant.time();
            if (Double.isNaN(start))
            {
                start = t;
            }
            sinceControl += Math.max(0.0, t - previousTime);
            if (firstControl || sinceControl >= cfg.controlPeriodS)
            {
                heldPower = controller.calculate(target, plant.velocity(), Math.max(sinceControl, 0.001));
                sinceControl = 0.0;
                firstControl = false;
            }
            double power = heldPower;
            double since = t - start;
            boolean pushing = disturb && since >= runS && since < runS + disturbanceS;
            plant.setPower(pushing ? power - disturbancePower : power);
            times.add(since);
            filtered.add(controller.getFilteredVelocity());
            powers.add(power);
            if (since >= endS)
            {
                break;
            }
        }

        Trial result = new Trial();
        double peak = 0.0;
        double lastOut = 0.0;
        double tailSum = 0.0;
        int tailCount = 0;
        double riseLevel = v0 + riseFraction * step;
        double filteredNoise = r.noiseTicks * Math.sqrt(filter / (2.0 - filter));
        double band = Math.max(settleBand * target, 4.0 * filteredNoise);
        List<Double> tailPowers = new ArrayList<>();
        double lowest = Double.MAX_VALUE;
        double lastOutAfter = runS + disturbanceS;
        for (int i = 0; i < times.size(); i++)
        {
            double t = times.get(i);
            double f = filtered.get(i);
            if (t > runS)
            {
                lowest = Math.min(lowest, f);
                if (t >= runS + disturbanceS && Math.abs(f - target) > band)
                {
                    lastOutAfter = t;
                }
                continue;
            }
            peak = Math.max(peak, f);
            if (result.rise < 0.0 && f >= riseLevel)
            {
                result.rise = t;
            }
            if (Math.abs(f - target) > band)
            {
                lastOut = t;
            }
            if (t >= runS - tailS)
            {
                tailSum += f;
                tailCount++;
                tailPowers.add(powers.get(i));
            }
        }
        double steady = tailCount > 0 ? tailSum / tailCount : 0.0;
        result.overshootPct = step > 0.0 ? Math.max(0.0, (peak - target - 2.0 * filteredNoise) / step * 100.0) : 0.0;
        result.errorPct = target > 0.0 ? (steady - target) / target * 100.0 : 0.0;
        result.settled = lastOut < runS - tailS;
        result.settleS = lastOut;
        double[] tp = new double[tailPowers.size()];
        for (int i = 0; i < tp.length; i++)
        {
            tp[i] = tailPowers.get(i);
        }
        result.jitter = TunerMath.std(tp);

        if (disturb && lowest < Double.MAX_VALUE)
        {
            result.dipPct = target > 0.0 ? Math.max(0.0, target - lowest - 2.0 * filteredNoise) / target * 100.0 : 0.0;
            result.recoverS = lastOutAfter - (runS + disturbanceS);
        }

        double cost = result.overshootPct * overshootWeight + Math.abs(result.errorPct) * errorWeight + result.jitter * jitterWeight;
        cost += result.rise < 0.0 ? neverRiseCost : result.rise * riseWeight;
        if (!result.settled)
        {
            cost += notSettledCost;
        }
        cost += result.dipPct * dipWeight + result.recoverS * recoverWeight;
        result.cost = cost;
        return result;
    }

    private double[] holdAndMeasure(Plant plant, Config cfg, double power, double timeoutS, String status)
    {
        plant.setPower(power);
        SteadyDetector detector = new SteadyDetector();
        double start = Double.NaN;
        boolean steady = false;
        while (true)
        {
            read(plant, status);
            double t = plant.time();
            if (Double.isNaN(start))
            {
                start = t;
            }
            detector.add(t, plant.velocity());
            if (t - start >= minSettleS && detector.isSteady())
            {
                steady = true;
                break;
            }
            if (t - start >= timeoutS)
            {
                break;
            }
        }
        if (steady)
        {
            waitExtra(plant, cfg.extraSettleS, status);
            double[] m = measureWindow(plant, status);
            return new double[]{m[0], m[1], 1.0};
        }
        return new double[]{detector.mean(), detector.residualStd(), 0.0};
    }

    private void waitExtra(Plant plant, double seconds, String status)
    {
        double start = Double.NaN;
        while (seconds > 0.0)
        {
            read(plant, status);
            double now = plant.time();
            if (Double.isNaN(start))
            {
                start = now;
            }
            if (now - start >= seconds)
            {
                return;
            }
        }
    }

    private double[] measureWindow(Plant plant, String status)
    {
        List<Double> t = new ArrayList<>();
        List<Double> v = new ArrayList<>();
        double start = Double.NaN;
        while (true)
        {
            read(plant, status);
            double now = plant.time();
            if (Double.isNaN(start))
            {
                start = now;
            }
            t.add(now);
            v.add(plant.velocity());
            if (now - start >= measureS)
            {
                break;
            }
        }
        double[] tt = new double[t.size()];
        double[] vv = new double[v.size()];
        for (int i = 0; i < tt.length; i++)
        {
            tt[i] = t.get(i);
            vv[i] = v.get(i);
        }
        double[] fit = TunerMath.fitLine(tt, vv);
        double[] residual = new double[tt.length];
        for (int i = 0; i < tt.length; i++)
        {
            residual[i] = vv[i] - (fit[0] + fit[1] * tt[i]);
        }
        return new double[]{TunerMath.mean(vv), TunerMath.std(residual)};
    }

    private double previousTime = 0.0;

    private void read(Plant plant, String status)
    {
        double before = plant.time();
        if (!plant.pump(status))
        {
            throw new Abort();
        }
        double now = plant.time();
        if (!Double.isNaN(lastTime))
        {
            double dt = now - lastTime;
            if (dt > 0.0 && dt < 0.1)
            {
                sumDt += dt;
                countDt++;
            }
        }
        previousTime = Double.isNaN(lastTime) ? before : lastTime;
        lastTime = now;
    }

    private static class SteadyDetector
    {
        private final List<Double> t = new ArrayList<>();
        private final List<Double> v = new ArrayList<>();

        void add(double time, double velocity)
        {
            t.add(time);
            v.add(velocity);
            while (t.size() > 1 && time - t.get(0) > windowS)
            {
                t.remove(0);
                v.remove(0);
            }
        }

        private boolean full()
        {
            return t.size() >= 8 && t.get(t.size() - 1) - t.get(0) >= windowS * 0.9;
        }

        boolean isSteady()
        {
            if (!full())
            {
                return false;
            }
            double[] tt = toArray(t);
            double[] vv = toArray(v);
            double[] fit = TunerMath.fitLine(tt, vv);
            double mean = TunerMath.mean(vv);
            double sumRes = 0.0;
            double sumT = 0.0;
            double meanT = TunerMath.mean(tt);
            for (int i = 0; i < tt.length; i++)
            {
                double res = vv[i] - (fit[0] + fit[1] * tt[i]);
                sumRes += res * res;
                sumT += (tt[i] - meanT) * (tt[i] - meanT);
            }
            double slopeSe = sumT > 0.0 ? Math.sqrt(sumRes / Math.max(1, tt.length - 2) / sumT) : 0.0;
            double change = Math.abs(fit[1]) * windowS;
            double allowed = Math.max(steadyDrift * Math.abs(mean), 2.5 * slopeSe * windowS);
            return change <= allowed;
        }

        double mean()
        {
            return TunerMath.mean(toArray(v));
        }

        double residualStd()
        {
            double[] tt = toArray(t);
            double[] vv = toArray(v);
            if (tt.length < 3)
            {
                return 0.0;
            }
            double[] fit = TunerMath.fitLine(tt, vv);
            double[] res = new double[tt.length];
            for (int i = 0; i < tt.length; i++)
            {
                res[i] = vv[i] - (fit[0] + fit[1] * tt[i]);
            }
            return TunerMath.std(res);
        }

        private static double[] toArray(List<Double> list)
        {
            double[] out = new double[list.size()];
            for (int i = 0; i < out.length; i++)
            {
                out[i] = list.get(i);
            }
            return out;
        }
    }
}
