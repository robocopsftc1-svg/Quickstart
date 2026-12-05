package org.firstinspires.ftc.teamcode.subsystems.Turret.fwheel;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.Turret.Shooter;

public class Flywheel
{
    private DcMotorEx shooter_driver;
    private DcMotorEx shooter_driver_two;

    private double encoderCPM = 28;

    private double gearRatio = 1;

    private double kV,kS,kP, MAX_TICKS_PER_SEC;
    private Shooter shooter;

    public Flywheel(HardwareMap hwMap)
    {
        shooter_driver = hwMap.get(DcMotorEx.class, "shooter_driver");
        shooter_driver_two = hwMap.get(DcMotorEx.class, "shooter_counter");
        shooter_driver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter = new Shooter(hardwareMap);
        kP = 0.0026;
        kS = 0.132;//
        MAX_TICKS_PER_SEC = 2437;
        double maxRPM = (MAX_TICKS_PER_SEC / encoderCPM) * 60.0 / gearRatio; // ~5222 RPM
        kV = (1-kS) / maxRPM;
    }

    public void setPower(double power)
    {
        shooter_driver.setPower(power);
    }
    public void setCounter(double power){
        double rpm = shooter.getCounterRPM();
        shooter_driver_two.setPower(rpm);
    }
    public void stopMotors()
    {
        shooter_driver.setPower(0);
    }
//
    public void setMotorRPM(double targetRPM)
    {
        //call this every loop
        double error = targetRPM - getRPM();
        double ff = (kV * targetRPM) + kS;
        double fb = error * kP;
        double power = ff+fb;

        setPower(power);
    }

    public double getTicksPerSec()
    {
        return shooter_driver.getVelocity();
    }

    public double getRPM()
    {
        return ((getTicksPerSec()/encoderCPM)*60)/gearRatio;
    }


}
