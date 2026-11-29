package org.firstinspires.ftc.teamcode.RobotInfo;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.AnalogInputController;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.CV.CV;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Stopper.Stopper;
import org.firstinspires.ftc.teamcode.subsystems.Turret.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret.Turret;
import org.firstinspires.ftc.teamcode.subsystems.deScorer.deScorer;
import org.firstinspires.ftc.teamcode.subsystems.Turret.fwheel.Flywheel;
//add flywheel class and pid to that
public class Robot {
    Intake intake;
    Shooter shooter;
    deScorer deScorer;
    Stopper stopper;
    CV limelight;
    Flywheel flywheel;
    ElapsedTime shootCount;
    AnalogInput axonEncoder;



    double kP = 0.8;                        // Speed multiplier (increase if too slow, decrease if it shakes)
    double DEADBAND = Math.toRadians(1.5);  // Stop moving when within 1.5 degrees of target
    double ZERO_OFFSET = 0.0;               // Analog angle (in radians) when turret points straight forward

    Turret turret;
    public enum robotStates {
        STOP,
        SHOOT,
        INTAKE,
        FLOWER,
        EXPEL
    }
    public robotStates currentState = robotStates.STOP;



    //add code to make limelight a mechanism class!!!

    public Robot(HardwareMap hardwareMap){
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        deScorer = new deScorer(hardwareMap);
        stopper = new Stopper(hardwareMap);
        limelight = new CV(hardwareMap);
        flywheel = new Flywheel(hardwareMap);
        shootCount = new ElapsedTime();
        turret = new Turret(hardwareMap);
        axonEncoder = hardwareMap.get(AnalogInput.class, "axon");
    }
    //teleop

    public void runIntake(){

        intake.in();

    }
    public void stopIntake(){
        intake.stop();
    }

    public void closeStopper(){
        stopper.close();
    }

    public double getIntakePower(){
        return intake.getPower();
    }
    public void expel(){
        intake.out();
        stopper.open();
    }
    public void runFlywheel(){
        flywheel.setMotorRPM(4080);
    }
    //shoot
    public void shoot(){
        runIntake();

        shootCount.reset();
        stopper.open();

    }
    public void flowerCollect(){
        deScorer.down();
        runIntake();
    }
    public void gateUp(){
        deScorer.up();
    }
    public void gateDown(){deScorer.down();}

    public double getAngle(){
        return turret.getAngle(true);
    }

    public void startApril(){
        limelight.scanApril();
    }

    public Pose megaTag2(double a, double b){
        return limelight.megaTag2(a,b);
    }

    public double powerCalc(){
        return shooter.calculateTurretPower(turret.getAngle(true), axonEncoder);
    }
    public void setServos(double p){
        shooter.setServoPower(p);
    }

    //autonomous

    public void robotUpdate(){
        switch(currentState){
            case STOP:
                stopIntake();
                closeStopper();
                flowerCollect();
                break;

            case EXPEL:
                expel();
                break;
            case SHOOT:
                shoot();
                break;
            case FLOWER:
                flowerCollect();
                break;
            case INTAKE:
                runIntake();
                closeStopper();
                gateDown();
                break;
        }
    }


}
