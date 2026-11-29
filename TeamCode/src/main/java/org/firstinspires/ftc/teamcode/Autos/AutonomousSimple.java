package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.pedropathing.follower.Follower;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import static com.pedropathing.api.Paths.*;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import org.firstinspires.ftc.teamcode.subsystems.Intake.Intake;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.subsystems.Turret.Shooter;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.commands.Commands.*;

@Autonomous (name="Auto", group = "OpMode")
public class AutonomousSimple extends OpMode {
    //constants
    private Follower follower;
    private Shooter shooterMachine;
    ElapsedTime runtime = new ElapsedTime();
    private Intake intakeMachine;
    private final PoseFactory p = PoseFactory.degrees();




    //poses (points that are used to crate points to go from a to b)
    //example poses
    private final Pose startPose = p.of(133.5,64.3,180);
    private final Pose park = p.of(84.7,132.3,90);

    private final Pose control = p.of(114.58, 106.19,180);
    private final Pose scorePose = p.of(85.86, 106.19, 270);

    private final Pose avoidance = p.of(113.45,102.86,270);
    //necessary for curve
    private final Pose controlPose = p.of(36, 60, 45);
    //note to self points entered as follows
    //p.of(x,y,heading);
    //our actual paths made from poses
    private Path park(){
        return line(startPose, park).linear(startPose, park);//line
        //return curve(startPose, controlPose, park).linear(startPose, park); //bezier curve
    }
    private Path startToScore() {
        return line(startPose, scorePose).linear(startPose, scorePose);
    }

    private Path updatedCorrectPath(){
        return line(startPose, avoidance).linear(startPose, avoidance);
    }
    private Path avoidanceToScore(){
        return line(avoidance, scorePose).linear(avoidance, scorePose);
    }
    private Path avoidanceToPark() {
        return line(avoidance, park).linear(avoidance, park);
    }
    private Path scoreToAvoidance(){
        return line(scorePose, avoidance).linear(scorePose, avoidance);
    }
    private Path parkToScore(){
        return curve(startPose, control, scorePose);
    }
    //command
    private Command autoRoutine() {
        return sequential(

                //instant(() -> intakeMachine.currentState = Intake.IntakeState.START),
                instant(() -> shooterMachine.currentShooterState = Shooter.ShooterState.HOLD),
                follow(follower, parkToScore()),
                // Add mechanism commands here.
                //
                instant(() -> shooterMachine.currentShooterState = Shooter.ShooterState.FIRE),
                //instant(() -> intakeMachine.currentState = Intake.IntakeState.BALL_DEPLOY),
                waitMs(5000),
                instant(() -> intakeMachine.currentState = Intake.IntakeState.STOP),
                instant(() -> shooterMachine.currentShooterState = Shooter.ShooterState.STOP),



                follow(follower, scoreToAvoidance()),
                follow(follower, avoidanceToPark())
        );
    }









    @Override
    public void init(){
        //
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        intakeMachine = new Intake(hardwareMap);
        shooterMachine = new Shooter(hardwareMap);
        Command pause = waitMs(500);
    }
    @Override
    public void start(){
        //
        schedule(autoRoutine());
    }//h
    @Override
    public void loop(){
        //
        follower.update();
        Scheduler.execute();
        intakeMachine.intakeUpdate();
        shooterMachine.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }

}
