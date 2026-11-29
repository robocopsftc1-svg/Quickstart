package org.firstinspires.ftc.teamcode.subsystems.Turret;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.HardwareNames;

//for now the code should be for the temporary fixed angle shooter with a single motor spinning the wheel out and the turret rotates
//motor that shoots: shooter_driver
//motor than spins turret:shooter_spin

//states:
//hold
//fire
//stop
public class Shooter {
    public static final double SHOOTER_POWER = 0.55;
    private static final DcMotorSimple.Direction SHOOTER_DRIVER = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction SHOOTER_SPIN = DcMotorSimple.Direction.FORWARD;
    public enum ShooterState {
        //
        HOLD, FIRE, STOP
    }
    public ShooterState currentShooterState = ShooterState.HOLD;
    private DcMotor shooter_driver;
    private DcMotor shooter_driver_two;
    private DcMotor shooter_spin;
    private double power = 0.0;
    private CRServo turret_left;
    private CRServo turret_right;

    public static double GEAR_RATIO = 3.0;     // e.g., 3.0 means servo spins 3 times per 1 turret rotation
    public static double kP = 0.015;           // Proportional gain (increase if too slow, decrease if oscillating)
    public static double MAX_VOLTAGE = 3.3;    // Exact max voltage from your Axon analog wire
    public static double DEADBAND_DEG = 1.5;   // Stop moving when within +/- 1.5 degrees

    // State variables to track multi-turn wrap-arounds across loop cycles
    private double lastServoDeg = -1;
    private int wrapCount = 0;




    public Shooter(HardwareMap hardwareMap){
        shooter_driver = hardwareMap.get(DcMotor.class, HardwareNames.SHOOTER_DRIVER);
        shooter_driver_two = hardwareMap.get(DcMotor.class, "shooter_counter");
        //shooter_spin = hardwareMap.get(DcMotor.class, HardwareNames.SHOOTER_SPIN);
        turret_left = hardwareMap.get(CRServo.class, HardwareNames.SHOOTER_LEFTSPIN);
        turret_right = hardwareMap.get(CRServo.class, HardwareNames.SHOOTER_RIGHTSPIN);
    }

    //public void spinShooting() {setPower(SHOOTER_POWER);}
    public void runFlywheel(){
        //
        shooter_driver.setPower(SHOOTER_POWER);
    }


    public double calculateTurretPower(AnalogInput axonAnalog, double targetTurretDeg) {
        // 1. Convert current voltage (0V - 3.3V) to raw servo shaft angle (0 - 360 deg)
        double voltage = axonAnalog.getVoltage();
        double currentServoDeg = (voltage / MAX_VOLTAGE) * 360.0;

        // 2. Initialize starting angle on the very first loop
        if (lastServoDeg < 0) {
            lastServoDeg = currentServoDeg;
        }

        // 3. Detect 0 <-> 360 wrap-arounds for multi-turn gearing
        double delta = currentServoDeg - lastServoDeg;
        if (delta < -180.0) {
            wrapCount++; // Crossed 360 -> 0 spinning forward
        } else if (delta > 180.0) {
            wrapCount--; // Crossed 0 -> 360 spinning backward
        }
        lastServoDeg = currentServoDeg;

        // 4. Calculate total continuous servo degrees and divide by GEAR_RATIO
        double totalServoDeg = (wrapCount * 360.0) + currentServoDeg;
        double currentTurretDeg = totalServoDeg / GEAR_RATIO;

        // 5. Compute shortest error to target angle
        double error = targetTurretDeg - currentTurretDeg;

        // 6. Stop jittering if we are close enough
        if (Math.abs(error) < DEADBAND_DEG) {
            return 0.0;
        }

        // 7. Calculate P-controller power and clamp between -1.0 and 1.0
        double power = error * kP;
        return Math.max(-1.0, Math.min(1.0, power));
    }

    public void setServoPower(double p){
        turret_right.setPower(p);
        turret_left.setPower(p);
    }



    public void update(){
        //
        switch(currentShooterState){
            case HOLD:
                //
                shooter_driver.setPower(0);
                shooter_driver_two.setPower(0);
            case FIRE:
                shooter_driver.setPower(SHOOTER_POWER);
                shooter_driver_two.setPower(1);
            case STOP:
                shooter_driver.setPower(0);
                shooter_driver_two.setPower(0);

        }
    }
}
