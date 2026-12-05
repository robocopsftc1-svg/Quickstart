package org.firstinspires.ftc.teamcode.mechanisms.drive;

import static java.lang.Double.isNaN;

import com.bylazar.configurables.annotations.Configurable;

// Ported from RoboCopsBiobuzz heading-lock branch (844640a). Same math and tuning; the only
// addition is blue alliance support: a blue pose is mirrored into the red frame first, so the
// red hive points below are used for both alliances.
// @Configurable: every public static below is live-tunable from Panels (HeadingLock).
@Configurable
public class HeadingLock
{
    public static double YAW_KP = 0.050;
    public static double YAW_MAX = 0.7;
    public static double YAW_DEADBAND_DEG = 1.0;

    // aimMultiplier picks: big error, nearly stopped, moving.
    public static double AIM_MULT_BIG_ERROR = 0.8;
    public static double AIM_MULT_STOPPED = 0.4;
    public static double AIM_MULT_MOVING = 0.575;
    public static double BIG_ERROR_DEG = 50;
    public static double STOPPED_SPEED_IN_PER_S = 2;

    private static final double RED_HIVE_X = 57.67;
    private static final double LOW_HIVE_Y = 56;
    private static final double HIGH_HIVE_Y = 88;
    private static final double SWITCH_Y = 72.0;
    private static final double SWITCH_BAND = 3.0;
    private static final double FIELD_SIZE = 144.0;

    public static double LAUNCH_ANGLE = Math.toRadians(90 - 30);
    public static double CELL_HEIGHT = 62;
    public static double SHOOTER_HEIGHT = 192 / 25.4;
    public static double PASS_THROUGH_POINT_RADIUS = 0;
    public static double REFERENCE_DISTANCE = 44;
    public static double REFERENCE_RPM = 2462;
    public static double MAX_RPM = 2437 / 28.0 * 60;

    public double aimMultiplier = AIM_MULT_MOVING;
    public double requiredRPM = REFERENCE_RPM;
    public double headingError = 0;
    public double hiveDistance = 0;
    public double leadOffsetDeg = 0;

    private boolean aimHigh = false;
    private double hiveX = RED_HIVE_X;
    private double hiveY = LOW_HIVE_Y;
    private boolean blueAlliance = false;

    public void setAlliance(boolean blue)
    {
        blueAlliance = blue;
    }

    private double clip(double v, double lo, double hi)
    {
        return Math.max(lo, Math.min(hi, v));
    }

    private double visionYawCommand(double txDeg)
    {
        if (Math.abs(txDeg) < YAW_DEADBAND_DEG) return 0.0;
        return aimMultiplier * clip(YAW_KP * txDeg, -YAW_MAX, YAW_MAX);
    }

    private void updateHive(double robotY)
    {
        if (robotY > SWITCH_Y + SWITCH_BAND) aimHigh = true;
        else if (robotY < SWITCH_Y - SWITCH_BAND) aimHigh = false;
        hiveY = aimHigh ? HIGH_HIVE_Y : LOW_HIVE_Y;
    }

    private double launchSpeed(double x)
    {
        double g = 32.174 * 12;
        double y = CELL_HEIGHT - SHOOTER_HEIGHT;
        double a = LAUNCH_ANGLE;
        return Math.sqrt(g * x * x / (2 * Math.pow(Math.cos(a), 2) * (x * Math.tan(a) - y)));
    }

    private double calculateShotVectorandUpdateHeading(double robotHeading, double hiveAngle, double vx, double vy)
    {
        double x = hiveDistance - PASS_THROUGH_POINT_RADIUS;
        double flywheelSpeed = launchSpeed(x);

        double robotSpeed = Math.hypot(vx, vy);
        double coordinateTheta = Math.atan2(vy, vx) - hiveAngle;

        double parallelComponent = -Math.cos(coordinateTheta) * robotSpeed;
        double perpendicularComponent = Math.sin(coordinateTheta) * robotSpeed;

        double time = x / (flywheelSpeed * Math.cos(LAUNCH_ANGLE));
        double ivr = x / time + parallelComponent;
        double nvr = Math.sqrt(ivr * ivr + perpendicularComponent * perpendicularComponent);
        double ndr = nvr * time;

        flywheelSpeed = launchSpeed(ndr);
        requiredRPM = REFERENCE_RPM * flywheelSpeed / launchSpeed(REFERENCE_DISTANCE - PASS_THROUGH_POINT_RADIUS);
        if (isNaN(requiredRPM))
        {
            requiredRPM = REFERENCE_RPM;
        }
        requiredRPM = clip(requiredRPM, 0, MAX_RPM);

        double headingVelCompOffset = Math.atan(perpendicularComponent / ivr);
        if (isNaN(headingVelCompOffset))
        {
            headingVelCompOffset = 0;
        }
        leadOffsetDeg = Math.toDegrees(headingVelCompOffset);

        return Math.IEEEremainder(Math.toDegrees(robotHeading - hiveAngle + headingVelCompOffset), 360.0);
    }

    // Pose in inches/radians, velocity in field-frame inches per second.
    public void update(double x, double y, double heading, double vx, double vy)
    {
        if (blueAlliance)
        {
            x = FIELD_SIZE - x;
            y = FIELD_SIZE - y;
            heading += Math.PI;
            vx = -vx;
            vy = -vy;
        }

        updateHive(y);

        double hiveAngle = Math.atan2(hiveY - y, hiveX - x);
        hiveDistance = Math.hypot(hiveX - x, hiveY - y);
        headingError = calculateShotVectorandUpdateHeading(heading, hiveAngle, vx, vy);

        if (Math.abs(headingError) > BIG_ERROR_DEG)
        {
            aimMultiplier = AIM_MULT_BIG_ERROR;
        }
        else if (Math.hypot(vx, vy) < STOPPED_SPEED_IN_PER_S)
        {
            aimMultiplier = AIM_MULT_STOPPED;
        }
        else
        {
            aimMultiplier = AIM_MULT_MOVING;
        }
    }

    // Counter-clockwise positive, same as the original (Pedro's turn convention).
    public double turnPower()
    {
        return -visionYawCommand(headingError);
    }

    public double getRequiredRPM()
    {
        return requiredRPM;
    }

    public boolean isAimingHigh()
    {
        return aimHigh;
    }
}
