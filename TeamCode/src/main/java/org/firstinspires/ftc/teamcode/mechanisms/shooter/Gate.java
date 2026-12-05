package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.HardwareNames;

public class Gate
{
    public static final double defaultClosedPosition = 0.90;
    public static final double defaultOpenPosition = 0.70;

    private static final int pwmMinUs = 500;
    private static final int pwmMaxUs = 2500;

    public static final double servoRangeDeg = 350.0;

    private Servo servo;
    private boolean open;
    private double closedPosition = defaultClosedPosition;
    private double openPosition = defaultOpenPosition;

    public Gate(HardwareMap hardwareMap)
    {
        servo = hardwareMap.get(Servo.class, HardwareNames.stopper);
        if (servo instanceof ServoImplEx)
        {
            ServoImplEx extended = (ServoImplEx) servo;
            extended.setPwmRange(new PwmControl.PwmRange(pwmMinUs, pwmMaxUs));
        }
        close();
    }

    public void open()
    {
        servo.setPosition(openPosition);
        open = true;
    }

    public void close()
    {
        servo.setPosition(closedPosition);
        open = false;
    }

    public void setClosedPosition(double position)
    {
        closedPosition = Math.max(0.0, Math.min(1.0, position));
        if (!open)
        {
            servo.setPosition(closedPosition);
        }
    }

    public void setOpenPosition(double position)
    {
        openPosition = Math.max(0.0, Math.min(1.0, position));
        if (open)
        {
            servo.setPosition(openPosition);
        }
    }

    public double getClosedPosition()
    {
        return closedPosition;
    }

    public double getOpenPosition()
    {
        return openPosition;
    }

    public void toggle()
    {
        if (open)
        {
            close();
        }
        else
        {
            open();
        }
    }

    public boolean isOpen()
    {
        return open;
    }
}
