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
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.RobotInfo.Robot;
public class AutoCommands {
    //constants
    Robot robot;
    Follower follower;

    public AutoCommands(Robot r, Follower f){
        robot = r;
        follower = f;
    }


    //commands
    public Command pause = waitMs(500);

    public Command flowerCollect() {
        return sequential(
                instant(() -> robot.currentState = Robot.robotStates.FLOWER)

        );
    }

    public Command shoot(){
        return sequential(
                instant(() -> robot.currentState = Robot.robotStates.SHOOT)
        );
    }

    public Command expel(){
        return sequential(
                instant(() -> robot.currentState = Robot.robotStates.EXPEL)
        );
    }

    public Command intake(){
        return sequential(
                instant(() -> robot.currentState = Robot.robotStates.INTAKE)
        );
    }

    public void update(){
        robot.robotUpdate();
    }
}
