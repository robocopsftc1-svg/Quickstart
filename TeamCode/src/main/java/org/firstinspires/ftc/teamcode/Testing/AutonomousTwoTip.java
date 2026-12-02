package org.firstinspires.ftc.teamcode.Testing;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.math.Pose;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.RobotInfo.Robot;
import org.firstinspires.ftc.teamcode.pedro.Constants;
@Autonomous(name="twotip", group="Auto")
public class AutonomousTwoTip extends OpMode {
    //
    private Robot robotMachine;
    private final PoseFactory p = PoseFactory.degrees();
    private Follower follower;
    private final Pose startPose = p.of(128.2,94.5,270);
    private final Pose control = p.of(115.83,117.76,270);
    private final Pose flower = p.of(128.23, 94.49, 0);
    private final Pose park = p.of(131.61,33.62,270);

    private Path startToFlower(){
        return curve(startPose, control, flower);
    }
    private Path flowerToScore(){
        return curve (flower, control, startPose);
    }
    private Path park(){
        return curve (startPose, control,park );
    }
    private Command autoRoutine(){
        return sequential(
                instant(() -> robotMachine.currentState= Robot.robotStates.SHOOT),
                waitMs(500),
                instant(() -> robotMachine.currentState = Robot.robotStates.STOP),
                follow(follower, startToFlower()),
                instant(() -> robotMachine.currentState = Robot.robotStates.FLOWER),
                waitMs(500),
                instant(() -> robotMachine.currentState = Robot.robotStates.STOP),
                follow(follower, flowerToScore()),
                instant(()->robotMachine.currentState = Robot.robotStates.SHOOT),
                waitMs(500),
                instant(() -> robotMachine.currentState = Robot.robotStates.STOP),
                follow(follower, park())

                );
    }
    @Override
    public void init(){
        Scheduler.reset();
        robotMachine = new Robot(hardwareMap);
        follower = Constants.create(hardwareMap);
        Command pause = waitMs(500);

        follower.setPose(startPose);

        follower.update();

    }
    @Override
    public void start(){
        //
        schedule(autoRoutine());
        robotMachine.runFlywheel();
        robotMachine.startApril();
    }
    @Override
    public void loop(){
        //
        Scheduler.execute();
        follower.update();
        robotMachine.robotUpdate();
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.update();
    }
}
