package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;

public class PinpointPose
{
    public static final double updatePeriodS = 0.05;
    public static final int maxBadReads = 5;

    private final GoBildaPinpointDriver pinpoint;
    private final double[] pose = new double[3];
    private final double[] velocity = new double[2];
    private final ElapsedTime timer = new ElapsedTime();
    private boolean hasRead = false;
    private boolean valid = false;
    private boolean healthy = true;
    private int badReads = 0;
    private String status = "not read yet";

    public PinpointPose(HardwareMap hardwareMap)
    {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.pinpoint);
    }

    public void configure()
    {
        try
        {
            pinpoint.setEncoderResolution(Constants.podType);
            pinpoint.setEncoderDirections(Constants.xPodDirection, Constants.yPodDirection);
            pinpoint.setOffsets(Constants.xPodOffsetIn, Constants.yPodOffsetIn, DistanceUnit.INCH);
        }
        catch (Exception e)
        {
            valid = false;
        }
    }

    public void setValid(boolean isValid)
    {
        valid = isValid;
    }

    public void setPose(double xIn, double yIn, double headingRad)
    {
        pinpoint.setPosition(new Pose2D(DistanceUnit.INCH, xIn, yIn, AngleUnit.RADIANS, headingRad));
        pose[0] = xIn;
        pose[1] = yIn;
        pose[2] = headingRad;
        hasRead = false;
        valid = true;
    }

    public boolean isValid()
    {
        return valid;
    }

    public double[] pose()
    {
        if (!valid)
        {
            return null;
        }
        refresh();
        if (!healthy)
        {
            return null;
        }
        return pose;
    }

    public boolean isHealthy()
    {
        return healthy;
    }

    public String getStatus()
    {
        return status;
    }

    public double[] poseNow()
    {
        if (!valid)
        {
            return null;
        }
        hasRead = false;
        refresh();
        if (!healthy)
        {
            return null;
        }
        return pose;
    }

    public double[] velocity()
    {
        refresh();
        return velocity;
    }

    public double heading()
    {
        refresh();
        return pose[2];
    }

    private void refresh()
    {
        if (!hasRead || timer.seconds() >= updatePeriodS)
        {
            hasRead = true;
            timer.reset();
            pinpoint.update();
            status = String.valueOf(pinpoint.getDeviceStatus());
            if (status.equals("READY"))
            {
                badReads = 0;
                healthy = true;
            }
            else
            {
                badReads++;
                if (badReads >= maxBadReads)
                {
                    healthy = false;
                }
            }
            pose[0] = pinpoint.getPosX(DistanceUnit.INCH);
            pose[1] = pinpoint.getPosY(DistanceUnit.INCH);
            pose[2] = pinpoint.getHeading(AngleUnit.RADIANS);
            velocity[0] = pinpoint.getVelX(DistanceUnit.INCH);
            velocity[1] = pinpoint.getVelY(DistanceUnit.INCH);
        }
    }
}
