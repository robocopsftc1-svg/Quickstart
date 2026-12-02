package org.firstinspires.ftc.teamcode.Autos;
import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.RobotInfo.Robot;
public class AutoPaths {
    private Follower follower;
    private final PoseFactory p;

    public AutoPaths(Follower f, PoseFactory p1){
        follower = f;
        p = p1;
    }

    //blue one tip
    public Path parkBlue(){
        final Pose startBluePose = p.of(85,126.8,270);
        final Pose controlBlue = p.of(115.83,117.76,270);
        final Pose parkBlue = p.of(131.61,33.62,0);
        return curve(startBluePose, controlBlue, parkBlue).linear(startBluePose, parkBlue);
    }

    //red one tip
    public Path parkRed(){
        final Pose startRedPose = p.of(56.7,14.7,90);
        final Pose controlRed = p.of(6.9,59.2,90);
        final Pose parkRed = p.of(9.33, 106.06, 90);
        return curve(startRedPose, controlRed, parkRed).linear(startRedPose, parkRed);
    }

    //getters and setters
    public Pose getStartBlue(){
        return p.of(85,126.8,270);
    }
    public Pose getStartRed(){
        return p.of(56.7, 14.7, 90);
    }

}
