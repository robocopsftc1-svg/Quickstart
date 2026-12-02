package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.HardwareNames;
import org.firstinspires.ftc.teamcode.subsystems.Localization.PinpointPose;

/**
 * Turret tracks the hives. It aims at (55, 48) while the robot's y is below 72 and at (55, 96)
 * while the robot's y is above 72.
 *
 * The turret servos (two Axon MAX Mk2, in standard servo mode) must be set up as "Servo" in the
 * robot configuration, not "Continuous Rotation Servo".
 *
 * On START the pose is set to x=0, y=0, heading=0 and the turret goes to its forward position.
 * From the robot's position and heading the code works out the turret angle that points at the
 * active hive point, then sets the servos to that angle. Move the robot by hand and the turret
 * follows.
 *
 * D-pad down:           reset x, y and heading to 0.
 * Hold X:               turret points straight forward (along the front of the robot), tracking
 *                       paused. Let go and it tracks again.
 * Bumpers:             hold right bumper to raise the gear ratio, left bumper to lower it. The ratio
 *                       on screen is the live value, copy it into GEAR_RATIO below when it is right.
 *                       Raise it if the turret turns too far, lower it if it does not turn far enough.
 * D-pad left / right:   tap to trim the forward position. Do this while holding X, until the
 *                       turret points exactly straight forward. Then copy the trim value shown on
 *                       screen into FORWARD_POSITION below.
 */
@TeleOp(name = "Turret Track Center Test", group = "Test")
public class TurretTrackCenterTest extends LinearOpMode
{
    // Points to aim at, in the same frame as the robot pose, in inches.
    // Below the switch line the turret aims at the low point, above it at the high point.
    static final double LOW_TARGET_X_IN = 55.0;
    static final double LOW_TARGET_Y_IN = 48.0;
    static final double HIGH_TARGET_X_IN = 55.0;
    static final double HIGH_TARGET_Y_IN = 96.0;
    static final double SWITCH_Y_IN = 72.0;
    // The turret only switches once the robot is this far past the line, so it does not flip
    // back and forth while y wobbles around 72. Set to 0 for a hard switch at exactly 72.
    static final double SWITCH_BAND_IN = 2.0;

    // Servo: Axon MAX Mk2 moves 0.175 degrees per microsecond, so 500-2500 us is 350 degrees.
    static final double SERVO_RANGE_DEG = 350.0;
    // Turret degrees per servo degree (servo teeth / turret teeth). This is the starting value,
    // tune it live with the bumpers and copy the result here.
    static final double GEAR_RATIO = 48.0 / 96.0;

    // Servo position (0 to 1) where the turret points straight forward.
    static final double FORWARD_POSITION = 0.545;
    // Flip this if the turret turns away from the target instead of toward it.
    static final boolean INVERT = true;

    // Wanted limit is 135 degrees either side. The servo may not be able to reach that far, and if
    // the forward position is not in the middle of its travel the two sides reach different
    // amounts. The real limit on each side is whichever is smaller; the screen shows both.
    static final double WANTED_LIMIT_DEG = 135.0;

    static final double TRIM_STEP = 0.005;
    static final double RATIO_PER_S = 0.15; // how fast holding a bumper changes the ratio

    @Override
    public void runOpMode()
    {
        PinpointPose pose = new PinpointPose(hardwareMap);
        //pose.configure();

        Servo left;
        Servo right;
        try
        {
            left = hardwareMap.get(Servo.class, HardwareNames.SHOOTER_LEFTSPIN);
            right = hardwareMap.get(Servo.class, HardwareNames.SHOOTER_RIGHTSPIN);
        }
        catch (IllegalArgumentException e)
        {
            telemetry.addLine("Turret servos not found as type Servo.");
            telemetry.addLine("In the robot configuration, change turret_left and turret_right");
            telemetry.addLine("from Continuous Rotation Servo to Servo, save, and run again.");
            telemetry.update();
            waitForStart();
            return;
        }
        left.setDirection(Servo.Direction.REVERSE);
        right.setDirection(Servo.Direction.FORWARD);
        for (Servo s : new Servo[]{left, right})
        {
            if (s instanceof ServoImplEx)
            {
                // Full 500-2500 us so the servo can use its whole 350 degrees.
                ((ServoImplEx) s).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
        }

        telemetry.addLine("Hold the robot still, point it at heading 0, then press START.");
        telemetry.update();
        waitForStart();

        pose.setPose(0, 0, 0);
        double forward = FORWARD_POSITION;
        double ratio = GEAR_RATIO;
        left.setPosition(forward);
        right.setPosition(forward);

        boolean wasDown = false;
        boolean wasLeft = false;
        boolean wasRight = false;
        boolean aimHigh = false;
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive())
        {
            if (gamepad1.dpad_down && !wasDown)
            {
                pose.setPose(0, 0, 0);
            }
            if (gamepad1.dpad_left && !wasLeft)
            {
                forward -= TRIM_STEP;
            }
            if (gamepad1.dpad_right && !wasRight)
            {
                forward += TRIM_STEP;
            }
            double dt = Math.min(timer.seconds(), 0.1);
            timer.reset();
            if (gamepad1.right_bumper)
            {
                ratio += RATIO_PER_S * dt;
            }
            if (gamepad1.left_bumper)
            {
                ratio = Math.max(0.05, ratio - RATIO_PER_S * dt);
            }
            wasDown = gamepad1.dpad_down;
            wasLeft = gamepad1.dpad_left;
            wasRight = gamepad1.dpad_right;

            double[] p = pose.pose();
            if (p == null)
            {
                telemetry.addLine("No pose yet");
                telemetry.update();
                continue;
            }

            // Pick which point to aim at from the robot's y.
            if (p[1] > SWITCH_Y_IN + SWITCH_BAND_IN)
            {
                aimHigh = true;
            }
            else if (p[1] < SWITCH_Y_IN - SWITCH_BAND_IN)
            {
                aimHigh = false;
            }
            double aimX = aimHigh ? HIGH_TARGET_X_IN : LOW_TARGET_X_IN;
            double aimY = aimHigh ? HIGH_TARGET_Y_IN : LOW_TARGET_Y_IN;

            // Robot position + heading -> angle the turret needs to be at (+ is clockwise).
            double bearing = Math.atan2(aimY - p[1], aimX - p[0]);
            double desiredDeg = -Math.toDegrees(bearing - p[2]);
            desiredDeg = Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(desiredDeg)),
                    Math.cos(Math.toRadians(desiredDeg))));

            // Limit the angle, then turn it into a servo position.
            // How far the servo can still go each way from the forward position.
            double plusReach = (INVERT ? forward : 1.0 - forward) * SERVO_RANGE_DEG * ratio;
            double minusReach = (INVERT ? 1.0 - forward : forward) * SERVO_RANGE_DEG * ratio;
            double maxPlus = Math.min(WANTED_LIMIT_DEG, plusReach);
            double maxMinus = Math.min(WANTED_LIMIT_DEG, minusReach);
            double targetDeg = Math.max(-maxMinus, Math.min(maxPlus, desiredDeg));
            double servoDeg = targetDeg / ratio;
            double offset = servoDeg / SERVO_RANGE_DEG;
            double position = forward + (INVERT ? -offset : offset);
            boolean holdForward = gamepad1.x;
            if (holdForward)
            {
                position = forward;
            }
            position = Math.max(0.0, Math.min(1.0, position));

            left.setPosition(position);
            right.setPosition(position);

            telemetry.addData("Mode", holdForward ? "HOLDING STRAIGHT FORWARD (X)" : "Tracking");
            telemetry.addData("Aiming at", "%.0f, %.0f (%s)", aimX, aimY, aimHigh ? "high" : "low");
            telemetry.addData("Robot x (in)", "%.1f", p[0]);
            telemetry.addData("Robot y (in)", "%.1f", p[1]);
            telemetry.addData("Robot heading (deg)", "%.1f", Math.toDegrees(p[2]));
            telemetry.addData("Desired turret angle (deg)", "%.1f", desiredDeg);
            telemetry.addData("Turret target (deg)", "%.1f%s", targetDeg,
                    targetDeg != desiredDeg ? " (at limit)" : "");
            telemetry.addData("Servo angle from forward (deg)", "%.1f", servoDeg);
            telemetry.addData("Servo position", "%.3f", position);
            telemetry.addData("Forward position (trim)", "%.3f", forward);
            telemetry.addData("Gear ratio (bumpers)", "%.3f", ratio);
            telemetry.addData("Turret reach (deg)", "clockwise %.1f, counterclockwise %.1f", maxPlus, maxMinus);
            telemetry.update();
        }
    }
}