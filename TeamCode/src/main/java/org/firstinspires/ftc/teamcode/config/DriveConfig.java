package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

public final class DriveConfig
{
    private DriveConfig()
    {
    }

    public static final DcMotorSimple.Direction frontLeftDirection  = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction backLeftDirection   = DcMotorSimple.Direction.REVERSE;
    public static final DcMotorSimple.Direction frontRightDirection = DcMotorSimple.Direction.FORWARD;
    public static final DcMotorSimple.Direction backRightDirection  = DcMotorSimple.Direction.FORWARD;

    public static void apply(DcMotor frontLeft, DcMotor backLeft, DcMotor frontRight, DcMotor backRight)
    {
        frontLeft.setDirection(frontLeftDirection);
        backLeft.setDirection(backLeftDirection);
        frontRight.setDirection(frontRightDirection);
        backRight.setDirection(backRightDirection);

        setupMotor(frontLeft);
        setupMotor(backLeft);
        setupMotor(frontRight);
        setupMotor(backRight);
    }

    private static void setupMotor(DcMotor motor)
    {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }
}
