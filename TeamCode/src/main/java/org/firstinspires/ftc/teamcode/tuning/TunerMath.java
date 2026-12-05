package org.firstinspires.ftc.teamcode.tuning;

import java.util.Arrays;

public final class TunerMath
{
    private TunerMath()
    {
    }

    public static double mean(double[] values)
    {
        if (values.length == 0)
        {
            return 0.0;
        }
        double sum = 0.0;
        for (double v : values)
        {
            sum += v;
        }
        return sum / values.length;
    }

    public static double std(double[] values)
    {
        if (values.length < 2)
        {
            return 0.0;
        }
        double m = mean(values);
        double sum = 0.0;
        for (double v : values)
        {
            sum += (v - m) * (v - m);
        }
        return Math.sqrt(sum / (values.length - 1));
    }

    public static double median(double[] values)
    {
        if (values.length == 0)
        {
            return 0.0;
        }
        double[] copy = Arrays.copyOf(values, values.length);
        Arrays.sort(copy);
        int mid = copy.length / 2;
        if (copy.length % 2 == 1)
        {
            return copy[mid];
        }
        return (copy[mid - 1] + copy[mid]) / 2.0;
    }

    public static double spreadFraction(double[] values)
    {
        if (values.length < 2)
        {
            return 0.0;
        }
        double[] copy = Arrays.copyOf(values, values.length);
        Arrays.sort(copy);
        double mid = median(copy);
        if (mid == 0.0)
        {
            return 0.0;
        }
        return (copy[copy.length - 1] - copy[0]) / Math.abs(mid);
    }

    public static double[] fitLine(double[] x, double[] y)
    {
        int n = x.length;
        if (n < 2)
        {
            return new double[]{n == 1 ? y[0] : 0.0, 0.0, 0.0};
        }
        double mx = mean(x);
        double my = mean(y);
        double sxx = 0.0;
        double sxy = 0.0;
        double syy = 0.0;
        for (int i = 0; i < n; i++)
        {
            sxx += (x[i] - mx) * (x[i] - mx);
            sxy += (x[i] - mx) * (y[i] - my);
            syy += (y[i] - my) * (y[i] - my);
        }
        if (sxx <= 0.0)
        {
            return new double[]{my, 0.0, 0.0};
        }
        double slope = sxy / sxx;
        double intercept = my - slope * mx;
        double r2 = syy > 0.0 ? (sxy * sxy) / (sxx * syy) : 1.0;
        return new double[]{intercept, slope, r2};
    }

    public static double slopeThroughPoint(double[] x, double[] y, double intercept)
    {
        double sxx = 0.0;
        double sxy = 0.0;
        for (int i = 0; i < x.length; i++)
        {
            sxx += x[i] * x[i];
            sxy += x[i] * (y[i] - intercept);
        }
        return sxx > 0.0 ? sxy / sxx : 0.0;
    }
}
