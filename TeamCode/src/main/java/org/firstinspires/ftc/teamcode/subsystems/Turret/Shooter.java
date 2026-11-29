package org.firstinspires.ftc.teamcode.subsystems.Turret;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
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

    double kP = 0.8;                        // Speed multiplier (increase if too slow, decrease if it shakes)
    double DEADBAND = Math.toRadians(1.5);  // Stop moving when within 1.5 degrees of target
    double ZERO_OFFSET = 0.0;               // Analog angle (in radians) when turret points straight forward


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


    public double calculateTurretPower(double targetAngleRad, AnalogInput axonEncoder) {
        // 1. Read current angle (0 to 2*PI) from Axon's 3.3V analog wire
        double currentAngleRad = (axonEncoder.getVoltage() / 3.3) * (2.0 * Math.PI);

        // 2. Wrap both angles to [-PI, PI] and find the shortest-path error
        double current = AngleUnit.normalizeRadians(currentAngleRad - ZERO_OFFSET);
        double target = AngleUnit.normalizeRadians(targetAngleRad);
        double error = AngleUnit.normalizeRadians(target - current);

        // 3. Stop if close enough to prevent jitter
        if (Math.abs(error) < DEADBAND) {
            return 0.0;
        }

        // 4. Scale error to power and clip to [-1.0, 1.0]
        double power = error * kP;
        return Range.clip(power, -1.0, 1.0);
    }

    public void setServoPower(double p){
        turret_left.setPower(p);
        turret_right.setPower(p);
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
