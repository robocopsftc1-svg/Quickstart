package org.firstinspires.ftc.teamcode.Autos;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.RobotInfo.Robot;
@Autonomous(name="Blue Auto One tip", group = "Auto")
public class AutonomousOneHiveTipBlue extends OpMode {
    //constants
    private Follower follower;
    private Robot robot;
    private final PoseFactory p = PoseFactory.degrees();
    AutoCommands commands;
    AutoPaths paths;
    ElapsedTime loopTimer = new ElapsedTime();

    private Command AutoRoutine(){
        return sequential(
                commands.shoot(),
                waitMs(500),
                follow(follower, paths.parkBlue())
        );
    }

    @Override
    public void init(){
        //
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        robot = new Robot(hardwareMap);
        commands = new AutoCommands(robot, follower);
        paths = new AutoPaths(follower, p);
        follower.setPose(paths.getStartRed());
        follower.update();
    }
    @Override
    public void start(){
        schedule(AutoRoutine());
    }
    @Override
    public void loop(){
        //
        Scheduler.execute();
        double loopTime = loopTimer.milliseconds();
        loopTimer.reset();
        follower.update();
        commands.update();

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Follower Mode", follower.mode());
        telemetry.addData("Robot state", robot.currentState);
        telemetry.addData("loop time", "%.2f", loopTime);
        telemetry.update();

    }
}
