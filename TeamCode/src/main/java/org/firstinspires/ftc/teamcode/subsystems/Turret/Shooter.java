package org.firstinspires.ftc.teamcode.subsystems.Turret;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.telemetry;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.HardwareNames;
import org.firstinspires.ftc.teamcode.subsystems.Localization.PinpointPose;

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
    private DcMotorEx shooter_driver_two;
    static final double TICKS_PER_REV = 28.0;
    private DcMotor shooter_spin;
    private double power = 0.0;
    private Servo turret_left;
    private Servo turret_right;

    //public static double GEAR_RATIO = 3.0;     // e.g., 3.0 means servo spins 3 times per 1 turret rotation
    public static double kP = 0.015;           // Proportional gain (increase if too slow, decrease if oscillating)
    public static double MAX_VOLTAGE = 3.3;    // Exact max voltage from your Axon analog wire
    public static double DEADBAND_DEG = 1.5;   // Stop moving when within +/- 1.5 degrees

    // State variables to track multi-turn wrap-arounds across loop cycles
    private double lastServoDeg = -1;
    private int wrapCount = 0;


    // Aim points (inches, same frame as the robot pose). Low point while y < 72, high point above.
    private static final double LOW_X = 55.0, LOW_Y = 48.0;
    private static final double HIGH_X = 55.0, HIGH_Y = 96.0;
    private static final double SWITCH_Y = 72.0;
    private static final double SWITCH_BAND = 2.0; // hysteresis so it doesn't flip while y wobbles

    private static final double SERVO_RANGE_DEG = 350.0; // 500-2500 us
    private static final double GEAR_RATIO = 48.0 / 96.0; // turret deg per servo deg
    private static final double FORWARD_POSITION = 0.545; // servo position for straight forward
    private static final boolean INVERT = true;
    private static final double LIMIT_DEG = 135.0; // wanted limit either side


    private boolean aimHigh = false;

    public Shooter(HardwareMap hardwareMap){
        shooter_driver = hardwareMap.get(DcMotor.class, HardwareNames.SHOOTER_DRIVER);
        shooter_driver_two = hardwareMap.get(DcMotorEx.class, "shooter_counter");
        //shooter_spin = hardwareMap.get(DcMotor.class, HardwareNames.SHOOTER_SPIN);
        turret_left = hardwareMap.get(Servo.class, HardwareNames.SHOOTER_LEFTSPIN);
        turret_right = hardwareMap.get(Servo.class, HardwareNames.SHOOTER_RIGHTSPIN);

        turret_left.setDirection(Servo.Direction.REVERSE);
        turret_right.setDirection(Servo.Direction.FORWARD);
        for (Servo s : new Servo[]{turret_left, turret_right})
        {
            if (s instanceof ServoImplEx)
            {
                ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
        }
        turret_left.setPosition(FORWARD_POSITION);
        turret_right.setPosition(FORWARD_POSITION);
    }

    //public void spinShooting() {setPower(SHOOTER_POWER);}
    public void runFlywheel(){
        //
        shooter_driver.setPower(SHOOTER_POWER);
        shooter_driver_two.setPower(-SHOOTER_POWER);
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




    public double track(double x, double y, double headingRad)
    {
        // Choose the aim point with hysteresis around the switch line.
        if (y > SWITCH_Y + SWITCH_BAND) aimHigh = true;
        else if (y < SWITCH_Y - SWITCH_BAND) aimHigh = false;
        double aimX = aimHigh ? HIGH_X : LOW_X;
        double aimY = aimHigh ? HIGH_Y : LOW_Y;

        // Bearing to target relative to the robot heading, wrapped to [-180, 180], clockwise positive.
        double desiredRad = -(Math.atan2(aimY - y, aimX - x) - headingRad);
        double desiredDeg = Math.toDegrees(Math.atan2(Math.sin(desiredRad), Math.cos(desiredRad)));

        // Clamp to the smaller of the wanted limit and what the servo can physically reach each side.
        double plusReach = (INVERT ? FORWARD_POSITION : 1.0 - FORWARD_POSITION) * SERVO_RANGE_DEG * GEAR_RATIO;
        double minusReach = (INVERT ? 1.0 - FORWARD_POSITION : FORWARD_POSITION) * SERVO_RANGE_DEG * GEAR_RATIO;
        double targetDeg = Math.max(-Math.min(LIMIT_DEG, minusReach),
                Math.min(Math.min(LIMIT_DEG, plusReach), desiredDeg));

        // Turret degrees -> servo position.
        double offset = (targetDeg / GEAR_RATIO) / SERVO_RANGE_DEG;
        double position = FORWARD_POSITION + (INVERT ? -offset : offset);
        position = Math.max(0.0, Math.min(1.0, position));

        turret_left.setPosition(position);
        turret_right.setPosition(position);
        return targetDeg;
    }
    public double getCounterRPM(){
        double ticksPerSec = shooter_driver_two.getVelocity();
        return (ticksPerSec / TICKS_PER_REV) * 60;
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
