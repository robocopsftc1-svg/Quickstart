package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.MecanumWheelPowers;

import java.util.ArrayList;
import java.util.List;

@Disabled
@TeleOp(name = "Strafe Check", group = "Test")
public class StrafeCheck extends LinearOpMode
{
    private static final double defaultPower = 0.3;
    private static final double moveS = 0.4;
    private static final double settleS = 0.7;
    private static final double minMoveIn = 0.75;
    private static final double maxTurnDeg = 6.0;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;
    private GoBildaPinpointDriver pinpoint;

    @Override
    public void runOpMode()
    {
        frontLeft = hardwareMap.get(DcMotor.class, HardwareNames.frontLeft);
        frontRight = hardwareMap.get(DcMotor.class, HardwareNames.frontRight);
        backLeft = hardwareMap.get(DcMotor.class, HardwareNames.backLeft);
        backRight = hardwareMap.get(DcMotor.class, HardwareNames.backRight);
        DriveConfig.apply(frontLeft, backLeft, frontRight, backRight);

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, HardwareNames.pinpoint);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(Constants.xPodDirection, Constants.yPodDirection);
        pinpoint.resetPosAndIMU();

        telemetry.addLine("Strafe Check: the robot will move about 4 in forward, back, left and right on its own.");
        telemetry.addLine("Put it on the floor with 2 ft clear on every side, hold it still, then press START.");
        telemetry.addData("X pod direction", Constants.xPodDirection);
        telemetry.addData("Y pod direction", Constants.yPodDirection);
        telemetry.update();
        waitForStart();

        List<String> report = new ArrayList<>();
        boolean forwardOk = move("Forward", defaultPower, 0.0, true, 1.0, report);
        boolean backOk = move("Backward", -defaultPower, 0.0, true, -1.0, report);
        boolean leftOk = move("Strafe left", 0.0, -defaultPower, false, 1.0, report);
        boolean rightOk = move("Strafe right", 0.0, defaultPower, false, -1.0, report);

        report.add("");
        if (forwardOk && backOk && leftOk && rightOk)
        {
            report.add("ALL FOUR OK: the Pinpoint and the wheels agree. If the auto still will not strafe, the cause is the Foresight strafe tuning, not the hardware.");
        }
        else
        {
            if (!forwardOk || !backOk)
            {
                report.add("FIX: the forward (X) pod reads backwards. Flip xPodDirection in Constants.java.");
            }
            if (!leftOk || !rightOk)
            {
                report.add("FIX: the strafe (Y) pod reads backwards. Flip yPodDirection in Constants.java.");
            }
            report.add("If it moved the wrong way or did not move at all, a drive motor direction or wiring is wrong instead.");
        }

        while (opModeIsActive())
        {
            for (String line : report)
            {
                telemetry.addLine(line);
            }
            telemetry.update();
        }
    }

    private boolean move(String name, double axial, double lateral, boolean alongX, double expectedSign, List<String> report)
    {
        pinpoint.update();
        double startX = pinpoint.getPosX(DistanceUnit.INCH);
        double startY = pinpoint.getPosY(DistanceUnit.INCH);
        double startHeading = pinpoint.getHeading(AngleUnit.DEGREES);

        double[] power = MecanumWheelPowers.calculate(axial, lateral, 0.0);
        frontLeft.setPower(power[0]);
        frontRight.setPower(power[1]);
        backLeft.setPower(power[2]);
        backRight.setPower(power[3]);
        sleepSeconds(moveS);
        stopDrive();
        sleepSeconds(settleS);

        pinpoint.update();
        double dx = pinpoint.getPosX(DistanceUnit.INCH) - startX;
        double dy = pinpoint.getPosY(DistanceUnit.INCH) - startY;
        double turn = pinpoint.getHeading(AngleUnit.DEGREES) - startHeading;

        double measured = alongX ? dx : dy;
        double other = alongX ? dy : dx;
        String axis = alongX ? "X" : "Y";
        boolean right = measured * expectedSign >= minMoveIn;
        boolean wrongWay = measured * expectedSign <= -minMoveIn;

        String verdict = right ? "OK" : (wrongWay ? "WRONG WAY" : "BARELY MOVED");
        report.add(String.format("%s: %s %.2f in, other axis %.2f in, turned %.1f deg -> %s", name, axis, measured, other, turn, verdict));
        if (Math.abs(turn) > maxTurnDeg)
        {
            report.add("  it rotated while driving straight, so one wheel direction or the wheel layout is off");
        }

        for (String line : report)
        {
            telemetry.addLine(line);
        }
        telemetry.update();
        return right;
    }

    private void stopDrive()
    {
        frontLeft.setPower(0.0);
        frontRight.setPower(0.0);
        backLeft.setPower(0.0);
        backRight.setPower(0.0);
    }

    private void sleepSeconds(double seconds)
    {
        sleep((long) (seconds * 1000.0));
    }
}
