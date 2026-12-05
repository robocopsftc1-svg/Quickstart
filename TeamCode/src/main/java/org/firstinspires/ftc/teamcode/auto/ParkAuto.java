package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.BulkReads;
import org.firstinspires.ftc.teamcode.util.MatchHandoff;

/** Drives forward off the wall to park. Red Park and Blue Park run the same path; only the name differs. */
public abstract class ParkAuto extends OpMode
{
    protected abstract String autoName();

    private static final double parkForwardIn = 10.0;

    private static final double pathTimeoutS = 6.0;

    private static final double drivePower = 0.4;
    private static final double clearWallS = 0.3;

    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private Follower follower;

    private Command root;
    private boolean following = false;
    private boolean stopped = false;
    private String status = "Waiting for start";

    @Override
    public void init()
    {
        Scheduler.reset();
        BulkReads.enable(hardwareMap);

        frontLeft  = hardwareMap.get(DcMotor.class, HardwareNames.frontLeft);
        backLeft   = hardwareMap.get(DcMotor.class, HardwareNames.backLeft);
        frontRight = hardwareMap.get(DcMotor.class, HardwareNames.frontRight);
        backRight  = hardwareMap.get(DcMotor.class, HardwareNames.backRight);
        DriveConfig.apply(frontLeft, backLeft, frontRight, backRight);

        try
        {
            follower = Constants.create(hardwareMap);
        }
        catch (Exception e)
        {
            follower = null;
        }
    }

    @Override
    public void init_loop()
    {
        BulkReads.clear();
        telemetry.addLine(autoName());
        telemetry.update();
    }

    @Override
    public void start()
    {
        Scheduler.reset();
        MatchHandoff.clear();
        if (follower != null)
        {
            Pose start = new Pose(0.0, 0.0, 0.0);
            follower.setPose(start);
            follower.update();
            root = odometryPlan(start, new Pose(parkForwardIn, 0.0, 0.0));
        }
        else
        {
            root = timedPlan();
        }

        Scheduler.schedule(root);
    }

    @Override
    public void loop()
    {
        BulkReads.clear();
        if (follower != null && following)
        {
            follower.update();
        }
        Scheduler.execute();

        if (!Scheduler.isScheduled(root))
        {
            if (!stopped)
            {
                stopped = true;
                stopDrive();
            }
            status = follower != null ? "Done - motors stopped" : "Done - holding still";
        }

        telemetry.addData("Status", status);
        telemetry.update();
    }

    @Override
    public void stop()
    {
        Scheduler.reset();
        stopDrive();
    }

    private Command odometryPlan(Pose start, Pose park)
    {
        return sequential(
                instant(() -> status = "Drive forward to park"),
                followPath(start, park).raceWith(waitMs(pathTimeoutS * 1000.0)));
    }

    private Command timedPlan()
    {
        return sequential(
                instant(() ->
                {
                    status = "No odometry - leaving the wall only";
                    setDrivePower(drivePower);
                }),
                waitMs(clearWallS * 1000.0),
                instant(this::stopDrive));
    }

    private Command followPath(Pose from, Pose to)
    {
        return Command.build()
                .setStart(() ->
                {
                    Path path = line(from, to).heading((curve, t) -> 0.0);
                    following = true;
                    follower.follow(path);
                })
                .setDone(() -> follower.atParametricEnd())
                .setEnd(condition ->
                {
                    following = false;
                    stopDrive();
                });
    }

    private void setDrivePower(double power)
    {
        frontLeft.setPower(power);
        frontRight.setPower(power);
        backLeft.setPower(power);
        backRight.setPower(power);
    }

    private void stopDrive()
    {
        setDrivePower(0.0);
    }
}
