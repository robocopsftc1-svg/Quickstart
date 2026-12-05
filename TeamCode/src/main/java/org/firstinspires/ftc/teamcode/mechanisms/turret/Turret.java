package org.firstinspires.ftc.teamcode.mechanisms.turret;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import org.firstinspires.ftc.teamcode.config.HardwareNames;

/** The turret does not aim. Both servos are sent to a fixed forward position and held there. */
public class Turret
{
    public static final double forwardPosition = 0.545;

    private static final double servoPulseMinUs = 500.0;
    private static final double servoPulseMaxUs = 2500.0;

    private final Servo leftServo;
    private final Servo rightServo;

    public Turret(HardwareMap hardwareMap)
    {
        try
        {
            leftServo = hardwareMap.get(Servo.class, HardwareNames.turretLeft);
            rightServo = hardwareMap.get(Servo.class, HardwareNames.turretRight);
        }
        catch (IllegalArgumentException e)
        {
            throw new IllegalStateException("turret_left / turret_right are not set up as type Servo. "
                    + "In the robot configuration change them from Continuous Rotation Servo to Servo.");
        }
        leftServo.setDirection(Servo.Direction.REVERSE);
        rightServo.setDirection(Servo.Direction.FORWARD);
        configurePulseRange(leftServo);
        configurePulseRange(rightServo);
    }

    private static void configurePulseRange(Servo servo)
    {
        if (servo instanceof ServoImplEx)
        {
            ((ServoImplEx) servo).setPwmRange(new PwmControl.PwmRange(servoPulseMinUs, servoPulseMaxUs));
        }
    }

    public void hold()
    {
        leftServo.setPosition(forwardPosition);
        rightServo.setPosition(forwardPosition);
    }
}
