package org.firstinspires.ftc.teamcode.util;

public class MecanumWheelPowers
{
    public static final double[] forward      = { 1.0,  1.0,  1.0,  1.0};
    public static final double[] backward     = {-1.0, -1.0, -1.0, -1.0};
    public static final double[] slideRight  = { 1.0, -1.0, -1.0,  1.0};
    public static final double[] slideLeft   = {-1.0,  1.0,  1.0, -1.0};
    public static final double[] turnRight   = { 1.0, -1.0,  1.0, -1.0};
    public static final double[] turnLeft    = {-1.0,  1.0, -1.0,  1.0};

    public static double[] calculate(double axial, double lateral, double yaw)
    {
        double[] turn = yaw >= 0.0 ? turnRight : turnLeft;
        double[] power = new double[4];
        for (int i = 0; i < 4; i++)
        {
            power[i] = axial * forward[i] + lateral * slideRight[i] + Math.abs(yaw) * turn[i];
        }
        return normalize(power);
    }

    private static double[] normalize(double[] power)
    {
        double max = 0.0;
        for (int i = 0; i < 4; i++)
        {
            max = Math.max(max, Math.abs(power[i]));
        }
        if (max > 1.0)
        {
            for (int i = 0; i < 4; i++)
            {
                power[i] /= max;
            }
        }
        return power;
    }

    public static double[] forward(double speed)    { return calculate(speed, 0.0, 0.0); }
    public static double[] backward(double speed)   { return calculate(-speed, 0.0, 0.0); }
    public static double[] slideRight(double speed) { return calculate(0.0, speed, 0.0); }
    public static double[] slideLeft(double speed)  { return calculate(0.0, -speed, 0.0); }
    public static double[] turnRight(double speed)  { return calculate(0.0, 0.0, speed); }
    public static double[] turnLeft(double speed)   { return calculate(0.0, 0.0, -speed); }
}
