package org.firstinspires.ftc.teamcode.TeleOps;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.RobotInfo.Robot;
@TeleOp(name="TeleOpRenewewed", group="TeleOp")
public class TeleOpRenewed extends LinearOpMode {
    //initialize


    Robot robotMachine;
    Follower follower;

    boolean fieldCentric = false;
    boolean lastButtonState = false;
    ElapsedTime loopTimer = new ElapsedTime();
    @Override
    public void runOpMode(){
        //init

        robotMachine = new Robot(hardwareMap);
        telemetry.addData("Robot Activated", robotMachine);
        follower = Constants.create(hardwareMap);
        double loopMs = loopTimer.milliseconds();
        //wait for play

        robotMachine.startApril();
        waitForStart();

        while(opModeIsActive()){
            //played
            robotMachine.runFlywheel();





            boolean currentY = gamepad1.y;

            double forward = -gamepad1.left_stick_y;
            double lateral = -gamepad1.left_stick_x;
            double turn = -gamepad1.right_stick_x;






            if(gamepad1.dpad_down){
                robotMachine.flywheelOffset-=25;
            }

            else if (gamepad1.right_trigger > 0.1) {
                robotMachine.currentState = Robot.robotStates.SHOOT;
            }

            else if(gamepad1.left_bumper){
                robotMachine.currentState = Robot.robotStates.EXPEL;
            }
            else if(gamepad1.right_bumper){
                robotMachine.currentState = Robot.robotStates.INTAKE;
            }
            else if(gamepad1.dpad_left){
                robotMachine.counterOffset-=25; //counter offset test system to change counterroller speed on the fly sae as flywheelOffset
            }
            else if(gamepad1.dpad_right){
                robotMachine.counterOffset+=25;

            }
            else if(gamepad1.dpad_up){
                robotMachine.flywheelOffset+=25;
            }
            else{
                robotMachine.currentState = Robot.robotStates.STOP;
            }






            if(currentY && !lastButtonState){
                fieldCentric = !fieldCentric;
            }
            lastButtonState = currentY;

            if(fieldCentric){
                follower.manual(ManualDrive.fieldCentric(forward, lateral, turn, follower.pose().heading()));
            } else{
                follower.manual(forward,lateral, turn);
            }

            //




            Pose visionPose = robotMachine.megaTag2(
                    follower.pose().heading(),
                    follower.velocity().omega
            );

            if (visionPose != null) {
                follower.setPose(visionPose);
            }
            telemetry.addData("loop time ms: ", "%.2f", loopMs);

            telemetry.addData("Right Bumper", gamepad1.right_bumper);
            telemetry.addData("Left Bumper", gamepad1.left_bumper);
            loopTimer.reset();
            telemetry.addData("Right Trigger", gamepad1.right_trigger);
            telemetry.addData(
                    "Intake Power",
                    robotMachine.getIntakePower()
            );
            telemetry.addData("current state", robotMachine.currentState);
            telemetry.addLine("CurrentRPM"+robotMachine.getFlywheelPower());
            telemetry.addData("Counter rpm", robotMachine.getCounterPower());
            telemetry.addData("robot state", robotMachine.currentState);
            follower.update();
            telemetry.update();
            robotMachine.robotUpdate();

        }
    }
}
