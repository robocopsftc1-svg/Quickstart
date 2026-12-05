package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.DriveConfig;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.mechanisms.drive.HeadingLock;
import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Gate;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.Shooter;
import org.firstinspires.ftc.teamcode.mechanisms.shooter.ShootingCycle;
import org.firstinspires.ftc.teamcode.mechanisms.turret.Turret;
import org.firstinspires.ftc.teamcode.util.LoopTimer;
import org.firstinspires.ftc.teamcode.util.MatchHandoff;
import org.firstinspires.ftc.teamcode.util.PowerMonitor;
import org.firstinspires.ftc.teamcode.util.MecanumWheelPowers;
import org.firstinspires.ftc.teamcode.util.PinpointPose;

public class Robot
{
    private static final double maxPowerChangePerS = 8.0;
    private static final double maxDecelPerS = 20.0;
    public static final double brownoutStartVolts = 10.5;
    public static final double brownoutFullVolts = 9.0;
    public static final double brownoutMinDriveScale = 0.5;
    private static final double stickCurve = 0.2;
    public static final double hiveXIn = 72.0;
    public static final double hiveYIn = 72.0;

    public static final double headingResetHoldS = 0.7;

    public static final double allianceNagPeriodS = 3.0;
    public static final boolean fieldCentricDefault = false;

    public static final double teleopStartX = 72.0;
    public static final double teleopStartY = 72.0;
    public static final double teleopStartHeadingRad = 0.0;
    public static final double shotSpeedStepRpm = 25.0;
    private static final double maxRampDtS = 0.1;
    private static final double loopWorstResetS = 2.0;
    private static final double cornerFixHoldS = 0.25;
    private static final double cornerFieldIn = 144.0;
    private static final double cornerSideIn = 9.0;
    private static final double cornerBackIn = 8.0;
    private static final double teleopLengthS = 120.0;
    private static final double flowersOpenRemainingS = 60.0;
    private static final double finalWarningRemainingS = 30.0;

    private static final String ok = "OK";
    private static final String unavailable = "NOT AVAILABLE - ";

    public final DcMotor frontLeft;
    public final DcMotor backLeft;
    public final DcMotor frontRight;
    public final DcMotor backRight;

    public Intake intake;
    public Shooter shooter;
    public Gate gate;
    public Turret turret;
    public ShootingCycle shootingCycle;

    private final HardwareMap hardwareMap;
    private boolean teleOpMode = false;
    private Gamepad pad;
    public PinpointPose pinpointPose;
    public final HeadingLock headingLock = new HeadingLock();
    private boolean headingLockHasPose = false;
    private boolean headingLockOn = false;
    private boolean handoffUsed = false;
    private boolean allianceKnown = false;
    private boolean allianceFixed = false;
    private boolean fixedBlue = false;
    private boolean blueAlliance = false;
    private double remaining = teleopLengthS;
    private final ElapsedTime runtime = new ElapsedTime();
    private final ElapsedTime driveTimer = new ElapsedTime();
    private final ElapsedTime cornerTimer = new ElapsedTime();
    private final ElapsedTime allianceNagTimer = new ElapsedTime();
    private final ElapsedTime flywheelTimer = new ElapsedTime();
    private final LoopTimer loopTimer = new LoopTimer();
    private boolean worstReset = false;
    private boolean flowersWarned = false;
    private boolean finalWarned = false;
    private boolean cornerHolding = false;
    private boolean cornerFired = false;
    private String cornerText = "none yet - hold X with the robot in the corner";
    private boolean flywheelLatched = false;
    private boolean cycleButtonWasDown = false;
    private boolean gateButtonWasDown = false;
    private boolean outtakeGateOpen = false;
    private boolean speedUpButtonWasDown = false;
    private boolean speedDownButtonWasDown = false;
    private boolean fieldCentric = fieldCentricDefault;
    private boolean fieldCentricButtonWasDown = false;
    private boolean fieldCentricActive = false;
    private boolean fieldCentricUsingField = false;
    private boolean headingZeroSet = false;
    private double headingZero = 0.0;
    private boolean yHolding = false;
    private boolean yResetDone = false;
    private final ElapsedTime yHoldTimer = new ElapsedTime();
    private boolean cycleWasRunning = false;
    private boolean shooting = false;
    private double frontLeftPower;
    private double frontRightPower;
    private double backLeftPower;
    private double backRightPower;
    private double lastFrontLeftWrite = Double.NaN;
    private double lastFrontRightWrite = Double.NaN;
    private double lastBackLeftWrite = Double.NaN;
    private double lastBackRightWrite = Double.NaN;

    public String intakeStatus = ok;
    public String shooterStatus = ok;
    public String gateStatus = ok;
    public String turretStatus = ok;
    public String pinpointStatus = ok;
    private PowerMonitor powerMonitor = null;

    public Robot(HardwareMap hardwareMap)
    {
        this.hardwareMap = hardwareMap;
        frontLeft  = hardwareMap.get(DcMotor.class, HardwareNames.frontLeft);
        backLeft   = hardwareMap.get(DcMotor.class, HardwareNames.backLeft);
        frontRight = hardwareMap.get(DcMotor.class, HardwareNames.frontRight);
        backRight  = hardwareMap.get(DcMotor.class, HardwareNames.backRight);
        DriveConfig.apply(frontLeft, backLeft, frontRight, backRight);

        intake = null;
        try
        {
            intake = new Intake(hardwareMap);
        }
        catch (Exception e)
        {
            intake = null;
            intakeStatus = unavailable + e.getMessage();
        }

        shooter = null;
        try
        {
            shooter = new Shooter(hardwareMap);
        }
        catch (Exception e)
        {
            shooter = null;
            shooterStatus = unavailable + e.getMessage();
        }

        gate = null;
        try
        {
            gate = new Gate(hardwareMap);
        }
        catch (Exception e)
        {
            gate = null;
            gateStatus = unavailable + e.getMessage();
        }

        turret = null;
        try
        {
            turret = new Turret(hardwareMap);
            turret.hold();
        }
        catch (Exception e)
        {
            turret = null;
            turretStatus = unavailable + e.getMessage();
        }

        shootingCycle = null;
        if (shooter != null && intake != null)
        {
            shootingCycle = new ShootingCycle(shooter, intake, gate);
            shootingCycle.setKeepFlywheelOn(true);
        }
    }

    public boolean hasIntake()
    {
        return intake != null;
    }

    public boolean hasShooter()
    {
        return shooter != null;
    }

    public boolean hasTurret()
    {
        return turret != null;
    }

    public boolean hasGate()
    {
        return gate != null;
    }

    public boolean canLaunch()
    {
        return shootingCycle != null;
    }

    private double hiveDistance()
    {
        if (pinpointPose == null || !pinpointPose.isValid())
        {
            return -1.0;
        }
        double[] where = pinpointPose.pose();
        if (where == null)
        {
            return -1.0;
        }
        return Math.hypot(hiveXIn - where[0], hiveYIn - where[1]);
    }

    private void updateShotSpeed()
    {
        if (shooter != null)
        {
            shooter.setDistance(hiveDistance());
        }
    }

    public void resetPowerLog()
    {
        if (powerMonitor != null)
        {
            powerMonitor.reset();
        }
    }

    public void update(Telemetry telemetry)
    {
        if (powerMonitor == null)
        {
            try
            {
                powerMonitor = new PowerMonitor(hardwareMap);
                powerMonitor.reset();
            }
            catch (Exception e)
            {
                powerMonitor = null;
            }
        }
        if (powerMonitor != null)
        {
            powerMonitor.update();
        }
        updateShotSpeed();
        if (teleOpMode)
        {
            updateTeleOp(telemetry);
            return;
        }
        if (shooter != null)
        {
            shooter.update();
        }
        if (intake != null)
        {
            intake.update();
        }
        if (shootingCycle != null)
        {
            shootingCycle.update();
        }
        if (telemetry != null)
        {
            addTelemetry(telemetry);
        }
    }

    public void addTelemetry(Telemetry telemetry)
    {
        if (powerMonitor != null)
        {
            powerMonitor.addTelemetry(telemetry);
        }
        if (shooter != null)
        {
            telemetry.addData("Shooter", shooter.getState());
            telemetry.addData("Shot speed", "%.0f rpm base at %.0f in from the hive", shooter.getBaseRpm(), hiveDistance());
        }
        else
        {
            telemetry.addData("Shooter", shooterStatus);
        }
        if (shootingCycle != null)
        {
            telemetry.addData("Shooting cycle", shootingCycle.getState());
        }
        if (gate == null)
        {
            telemetry.addData("Gate", gateStatus);
        }
        else
        {
            telemetry.addData("Gate", gate.isOpen() ? "OPEN" : "closed");
        }
        if (shooter != null && shooter.usesVelocityControl())
        {
            telemetry.addData("Flywheel", "%.0f of %.0f rpm", shooter.getRpm(), shooter.getTargetRpm());
            telemetry.addData("Speed trim", "%+.0f rpm (D-pad up/down, B resets)", shooter.getSpeedTrimRpm());
        }
        telemetry.addData("Turret", turret != null ? String.format("held at %.3f", Turret.forwardPosition) : turretStatus);
    }

    public void stopMechanisms()
    {
        if (shootingCycle != null)
        {
            shootingCycle.cancel();
        }
        if (shooter != null)
        {
            shooter.stopAll();
        }
        if (intake != null)
        {
            intake.stop();
        }
        if (gate != null)
        {
            gate.close();
        }
    }

    public void teleOpInit(Gamepad gamepad, boolean blue)
    {
        allianceFixed = true;
        fixedBlue = blue;
        teleOpInit(gamepad);
    }

    public void teleOpInit(Gamepad gamepad)
    {
        pad = gamepad;
        if (intake == null)
        {
            throw new IllegalStateException("Intake " + intakeStatus);
        }
        loadHandoff();
        setupPoseSource();
        teleOpMode = true;
    }

    public void chooseAlliance(boolean red, boolean blue)
    {
        if (allianceFixed)
        {
            return;
        }
        boolean wasKnown = allianceKnown;
        boolean wasBlue = blueAlliance;
        if (red)
        {
            allianceKnown = true;
            blueAlliance = false;
        }
        else if (blue)
        {
            allianceKnown = true;
            blueAlliance = true;
        }
        if (pad != null && allianceKnown && (!wasKnown || wasBlue != blueAlliance))
        {
            pad.rumbleBlips(blueAlliance ? 2 : 1);
        }
    }

    public void initTelemetry(Telemetry telemetry)
    {
        telemetry.addData("Turret", turretStatus);
        telemetry.addData("Pinpoint", pinpointStatus);
        telemetry.addData("Shooter", shooterStatus);
        telemetry.addData("Gate", gateStatus);
        if (!allianceKnown)
        {
            telemetry.addLine("*** ALLIANCE NOT SET *** D-pad left = RED, D-pad right = BLUE. If you start now it drives as RED.");
            if (pad != null && allianceNagTimer.seconds() >= allianceNagPeriodS)
            {
                allianceNagTimer.reset();
                pad.rumbleBlips(3);
            }
        }
        telemetry.addData("Alliance", allianceText());
        telemetry.addData("Heading from auto", handoffText());
        if (allianceFixed)
        {
            telemetry.addData("Status", "Initialized - alliance is set by this opmode, press START");
        }
        else
        {
            telemetry.addData("Status", "Initialized - D-pad left = RED, D-pad right = BLUE, then press START");
        }
        telemetry.update();
    }

    public void teleOpStart()
    {
        captureHeadingZero();
        setTeleOpStartPose();
        resetPowerLog();
        runtime.reset();
        flywheelLatched = true;
        flywheelTimer.reset();
    }

    public void stopTeleOp()
    {
        if (shooter != null)
        {
            shooter.stopAll();
        }
    }

    public void toggleFieldCentric(boolean button)
    {
        if (button && !fieldCentricButtonWasDown)
        {
            yHolding = true;
            yResetDone = false;
            yHoldTimer.reset();
        }
        if (button && yHolding && !yResetDone && yHoldTimer.seconds() >= headingResetHoldS)
        {
            yResetDone = true;
            resetDriverForward();
        }
        if (!button && fieldCentricButtonWasDown)
        {
            if (yHolding && !yResetDone)
            {
                fieldCentric = !fieldCentric;
            }
            yHolding = false;
        }
        fieldCentricButtonWasDown = button;
    }

    private void captureHeadingZero()
    {
        if (pinpointPose != null)
        {
            headingZero = pinpointPose.heading();
            headingZeroSet = true;
        }
    }

    private void resetDriverForward()
    {
        if (pinpointPose == null)
        {
            return;
        }
        if (pinpointPose.isValid())
        {
            double[] where = pinpointPose.pose();
            if (where != null)
            {
                double driverForward = MatchHandoff.driverForwardHeading(allianceKnown && blueAlliance);
                pinpointPose.setPose(where[0], where[1], driverForward);
            }
        }
        captureHeadingZero();
        if (pad != null)
        {
            pad.rumbleBlips(1);
        }
    }

    public boolean isFieldCentric()
    {
        return fieldCentric;
    }

    private double[] driverToRobot(double forward, double right)
    {
        fieldCentricActive = false;
        fieldCentricUsingField = false;
        if (!fieldCentric || pinpointPose == null)
        {
            return new double[] {forward, right};
        }
        double turned;
        double[] where = null;
        if (pinpointPose.isValid())
        {
            where = pinpointPose.pose();
        }
        if (where != null)
        {
            double driverForward = MatchHandoff.driverForwardHeading(allianceKnown && blueAlliance);
            turned = where[2] - driverForward;
            fieldCentricUsingField = true;
        }
        else
        {
            if (!headingZeroSet)
            {
                captureHeadingZero();
            }
            turned = pinpointPose.heading() - headingZero;
        }
        fieldCentricActive = true;
        double cos = Math.cos(turned);
        double sin = Math.sin(turned);
        return new double[] {forward * cos - right * sin, forward * sin + right * cos};
    }

    public void control(double axialStick, double lateralStick, double yawStick)
    {
        drive(axialStick, lateralStick, stickCurve(yawStick));
    }

    public void control(double axialStick, double lateralStick, double yawStick, boolean headingLockButton)
    {
        headingLockHasPose = updateHeadingLock(headingLockButton);
        headingLockOn = headingLockButton && headingLockHasPose;
        if (headingLockOn)
        {
            drive(axialStick, lateralStick, -headingLock.turnPower());
        }
        else
        {
            drive(axialStick, lateralStick, stickCurve(yawStick));
        }
    }

    // While the lock is held, read the Pinpoint every loop. pose() is throttled to 20 Hz, and a
    // 50 ms old heading inside this P loop makes it overshoot once the robot starts moving.
    private boolean updateHeadingLock(boolean fresh)
    {
        if (pinpointPose == null || !pinpointPose.isValid())
        {
            return false;
        }
        double[] where = fresh ? pinpointPose.poseNow() : pinpointPose.pose();
        if (where == null)
        {
            return false;
        }
        double[] velocity = pinpointPose.velocity();
        headingLock.setAlliance(allianceKnown && blueAlliance);
        headingLock.update(where[0], where[1], where[2], velocity[0], velocity[1]);
        return true;
    }

    private void drive(double axialStick, double lateralStick, double yaw)
    {
        double axial = stickCurve(axialStick);
        double lateral = stickCurve(lateralStick);
        double[] driven = driverToRobot(axial, lateral);
        axial = driven[0];
        lateral = driven[1];

        double[] power = MecanumWheelPowers.calculate(axial, lateral, yaw);
        double driveScale = brownoutDriveScale();
        for (int i = 0; i < power.length; i++)
        {
            power[i] *= driveScale;
        }

        double dt = Math.min(driveTimer.seconds(), maxRampDtS);
        driveTimer.reset();
        double maxStep = maxPowerChangePerS * dt;
        double decelStep = maxDecelPerS * dt;

        frontLeftPower = ramp(frontLeftPower, power[0], maxStep, decelStep);
        frontRightPower = ramp(frontRightPower, power[1], maxStep, decelStep);
        backLeftPower = ramp(backLeftPower, power[2], maxStep, decelStep);
        backRightPower = ramp(backRightPower, power[3], maxStep, decelStep);

        if (frontLeftPower != lastFrontLeftWrite)
        {
            lastFrontLeftWrite = frontLeftPower;
            frontLeft.setPower(frontLeftPower);
        }
        if (frontRightPower != lastFrontRightWrite)
        {
            lastFrontRightWrite = frontRightPower;
            frontRight.setPower(frontRightPower);
        }
        if (backLeftPower != lastBackLeftWrite)
        {
            lastBackLeftWrite = backLeftPower;
            backLeft.setPower(backLeftPower);
        }
        if (backRightPower != lastBackRightWrite)
        {
            lastBackRightWrite = backRightPower;
            backRight.setPower(backRightPower);
        }
    }

    public void control(boolean inButton, boolean outButton, Intake intakeSubsystem)
    {
        if (intakeSubsystem == null || cycleRunning())
        {
            return;
        }
        if (outButton)
        {
            intakeSubsystem.out();
            if (gate != null && !gate.isOpen())
            {
                gate.open();
                outtakeGateOpen = true;
            }
            return;
        }
        if (outtakeGateOpen)
        {
            if (gate != null)
            {
                gate.close();
            }
            outtakeGateOpen = false;
        }
        if (inButton)
        {
            intakeSubsystem.in();
        }
        else
        {
            intakeSubsystem.stop();
        }
    }

    public void controlShotSpeed(boolean upButton, boolean downButton, boolean resetButton)
    {
        if (shooter != null)
        {
            if (upButton && !speedUpButtonWasDown)
            {
                shooter.adjustSpeedTrim(shotSpeedStepRpm);
            }
            if (downButton && !speedDownButtonWasDown)
            {
                shooter.adjustSpeedTrim(-shotSpeedStepRpm);
            }
            if (resetButton)
            {
                shooter.resetSpeedTrim();
            }
        }
        speedUpButtonWasDown = upButton;
        speedDownButtonWasDown = downButton;
    }

    public void control(boolean shootButton, ShootingCycle cycle)
    {
        if (cycle == null)
        {
            return;
        }
        cycle.setHold(shootButton);
        if (shootButton)
        {
            if (cycle.isDone())
            {
                double spinningS = 0.0;
                if (flywheelLatched)
                {
                    spinningS = flywheelTimer.seconds();
                }
                else
                {
                    flywheelTimer.reset();
                }
                flywheelLatched = false;
                cycle.start(spinningS);
            }
        }
        else if (cycleButtonWasDown && cycle.isRunning())
        {
            cycle.cancel();
        }
        cycleButtonWasDown = shootButton;
    }

    public void control(boolean toggleButton, Gate gateSubsystem)
    {
        if (gateSubsystem != null && !cycleRunning() && toggleButton && !gateButtonWasDown)
        {
            gateSubsystem.toggle();
        }
        gateButtonWasDown = toggleButton;
    }

    public void control(boolean fixButton, PinpointPose pinpoint)
    {
        if (!fixButton)
        {
            cornerHolding = false;
            cornerFired = false;
            return;
        }
        if (!cornerHolding)
        {
            cornerHolding = true;
            cornerTimer.reset();
            return;
        }
        if (cornerFired || cornerTimer.seconds() < cornerFixHoldS)
        {
            return;
        }
        cornerFired = true;
        applyCornerFix(pinpoint);
    }

    private void setTeleOpStartPose()
    {
        if (pinpointPose == null || pinpointPose.isValid())
        {
            return;
        }
        pinpointPose.setPose(teleopStartX, teleopStartY, teleopStartHeadingRad);
        cornerText = String.format("START POSE: %.1f, %.1f, %.0f deg (hold X in your corner to relocalize)", teleopStartX, teleopStartY, Math.toDegrees(teleopStartHeadingRad));
    }

    private void applyCornerFix(PinpointPose pinpoint)
    {
        boolean blue = allianceKnown && blueAlliance;
        double x = cornerSideIn;
        double y = cornerBackIn;
        if (blue)
        {
            x = cornerFieldIn - x;
            y = cornerFieldIn - y;
        }
        double cornerHeading = MatchHandoff.driverForwardHeading(blue);

        boolean pinpointFixed = false;
        if (pinpoint != null)
        {
            pinpoint.setPose(x, y, cornerHeading);
            pinpointFixed = true;
        }
        String corner = "RED corner (0, 0)";
        if (blue)
        {
            corner = "BLUE corner (144, 144)";
        }
        else if (!allianceKnown)
        {
            corner = "RED corner (0, 0) - alliance not set";
        }
        if (pinpointFixed)
        {
            cornerText = String.format("%s - pose set to %.1f, %.1f, %.0f deg", corner, x, y, Math.toDegrees(cornerHeading));
        }
        else
        {
            cornerText = corner + " - no Pinpoint found, nothing changed";
        }
        if (pad != null)
        {
            pad.rumbleBlips(2);
        }
    }

    private void updateTeleOp(Telemetry telemetry)
    {
        loopTimer.tick();
        if (!worstReset && runtime.seconds() >= loopWorstResetS)
        {
            worstReset = true;
            loopTimer.resetWorst();
        }
        checkTimeWarnings();

        if (cycleRunning())
        {
            shooting = true;
        }
        else
        {
            shooting = flywheelLatched;
            if (shooter != null)
            {
                if (shooting)
                {
                    shooter.shoot();
                    shooter.update();
                }
                else
                {
                    shooter.stopShooter();
                }
            }
        }

        if (shootingCycle != null)
        {
            shootingCycle.update();
            boolean cycleNowRunning = shootingCycle.isRunning();
            if (cycleWasRunning && !cycleNowRunning)
            {
                flywheelLatched = true;
            }
            cycleWasRunning = cycleNowRunning;
        }

        showTeleOpTelemetry(telemetry);
    }

    private boolean cycleRunning()
    {
        return shootingCycle != null && shootingCycle.isRunning();
    }

    private void checkTimeWarnings()
    {
        remaining = teleopLengthS - runtime.seconds();
        if (!flowersWarned && remaining <= flowersOpenRemainingS)
        {
            flowersWarned = true;
            if (pad != null)
            {
                pad.rumbleBlips(2);
            }
        }
        if (!finalWarned && remaining <= finalWarningRemainingS)
        {
            finalWarned = true;
            if (pad != null)
            {
                pad.rumbleBlips(3);
            }
        }
    }

    private double stickCurve(double value)
    {
        return value * (1.0 - stickCurve) + value * value * value * stickCurve;
    }

    private double brownoutDriveScale()
    {
        if (powerMonitor == null)
        {
            return 1.0;
        }
        double volts = powerMonitor.getVolts();
        if (volts <= 1.0 || volts >= brownoutStartVolts)
        {
            return 1.0;
        }
        if (volts <= brownoutFullVolts)
        {
            return brownoutMinDriveScale;
        }
        double fraction = (volts - brownoutFullVolts) / (brownoutStartVolts - brownoutFullVolts);
        return brownoutMinDriveScale + (1.0 - brownoutMinDriveScale) * fraction;
    }

    private double ramp(double current, double target, double maxStep, double decelStep)
    {
        boolean sameSide = current * target >= 0.0;
        if (sameSide && Math.abs(target) <= Math.abs(current))
        {
            double slowDelta = target - current;
            return current + Math.max(-decelStep, Math.min(decelStep, slowDelta));
        }
        double delta = target - current;
        return current + Math.max(-maxStep, Math.min(maxStep, delta));
    }

    private void setupPoseSource()
    {
        pinpointPose = null;
        pinpointStatus = ok;
        try
        {
            pinpointPose = new PinpointPose(hardwareMap);
            if (!handoffUsed)
            {
                pinpointPose.configure();
            }
            pinpointPose.setValid(handoffUsed);
        }
        catch (Exception e)
        {
            pinpointPose = null;
            pinpointStatus = unavailable + e.getMessage();
        }
    }

    private void loadHandoff()
    {
        handoffUsed = MatchHandoff.isFresh();
        if (allianceFixed)
        {
            allianceKnown = true;
            blueAlliance = fixedBlue;
            handoffUsed = handoffUsed && MatchHandoff.isBlue() == fixedBlue;
            return;
        }
        if (handoffUsed)
        {
            allianceKnown = true;
            blueAlliance = MatchHandoff.isBlue();
        }
    }

    private String allianceText()
    {
        if (!allianceKnown)
        {
            return "not set - aiming as RED";
        }
        if (blueAlliance)
        {
            return "BLUE";
        }
        return "RED";
    }

    private String handoffText()
    {
        if (!handoffUsed)
        {
            return "none - put the robot in the corner and hold X";
        }
        return String.format("%.0f s old, robot at %.0f deg on the field", MatchHandoff.getAgeS(), Math.toDegrees(MatchHandoff.getHeading()));
    }

    private String driveModeText()
    {
        if (!fieldCentric)
        {
            return "ROBOT centric (Y to switch)";
        }
        if (!fieldCentricActive)
        {
            return "robot centric for now - no Pinpoint found (Y to switch)";
        }
        if (fieldCentricUsingField)
        {
            return "DRIVER centric, using the field heading (tap Y to switch, hold Y with the robot facing away from you to re-aim)";
        }
        return "DRIVER centric, forward = how the robot faced at start (tap Y to switch, hold Y with the robot facing away from you to re-aim)";
    }

    private void showTeleOpTelemetry(Telemetry telemetry)
    {
        if (powerMonitor != null)
        {
            powerMonitor.addTelemetry(telemetry);
        }
        telemetry.addData("Time left", "%.0f s", Math.max(0, remaining));
        telemetry.addData("Loop time", "%.1f ms avg, %.1f ms worst", loopTimer.getAverageMs(), loopTimer.getWorstMs());

        if (pinpointPose != null && pinpointPose.isValid())
        {
            double[] where = pinpointPose.pose();
            if (where != null)
            {
                telemetry.addData("Heading (Pinpoint)", "%.0f deg", Math.toDegrees(where[2]));
            }
            else
            {
                telemetry.addData("Heading (Pinpoint)", "LOST - status %s (distance-based shot speed is off until it recovers)", pinpointPose.getStatus());
            }
        }
        else
        {
            telemetry.addData("Heading (Pinpoint)", pinpointPose == null ? "no Pinpoint (see Pinpoint line at init)" : "field position not set yet - hold X in your corner (driving works without it)");
        }
        telemetry.addData("Driving", driveModeText());
        if (headingLockHasPose)
        {
            telemetry.addData("Heading lock (left trigger)", "%s, %s hive, error %.1f deg, lead %.1f deg, %.0f in, %.0f rpm calc",
                    headingLockOn ? "ON" : "off", headingLock.isAimingHigh() ? "high" : "low", headingLock.headingError, headingLock.leadOffsetDeg, headingLock.hiveDistance, headingLock.getRequiredRPM());
        }
        else
        {
            telemetry.addData("Heading lock (left trigger)", "no field position - stick turning only");
        }
        telemetry.addData("Alliance", allianceText());
        telemetry.addData("Corner fix", cornerText);
        telemetry.addData("Turret", turret != null ? String.format("held at %.3f", Turret.forwardPosition) : turretStatus);

        if (shooter == null)
        {
            telemetry.addData("Shooter", shooterStatus);
        }
        else
        {
            if (shooting)
            {
                telemetry.addData("Shooter", "RUNNING - %s", shooter.getState());
            }
            else
            {
                telemetry.addData("Shooter", "off");
            }
            String encoderNote = "";
            if (!shooter.isSpeedControlled())
            {
                encoderNote = " (no encoder, plain power)";
            }
            telemetry.addData("Shooter wheel power", "%.2f%s", shooter.getShooterPower(), encoderNote);
            telemetry.addData("Shot speed", "%.0f rpm base, hive %.0f in away (-1 = no position)", shooter.getBaseRpm(), hiveDistance());
            telemetry.addData("Shooter speed", "%.0f rpm (target %.0f)", shooter.getRpm(), shooter.getTargetRpm());
            telemetry.addData("Speed trim", "%+.0f rpm (D-pad up/down, B resets)", shooter.getSpeedTrimRpm());
            if (shootingCycle != null)
            {
                telemetry.addData("Shot cycle (right trigger)", shootingCycle.getState());
            }
            if (!shooter.hasCounterRoller())
            {
                telemetry.addData("Counter roller", "not in config (shooter_counter)");
            }
            else if (shooting)
            {
                telemetry.addData("Counter roller", "RUNNING");
            }
            else
            {
                telemetry.addData("Counter roller", "off");
            }
        }
    }

    public void setDrive(double axial, double lateral, double yaw)
    {
        double[] power = MecanumWheelPowers.calculate(axial, lateral, yaw);
        frontLeft.setPower(power[0]);
        frontRight.setPower(power[1]);
        backLeft.setPower(power[2]);
        backRight.setPower(power[3]);
    }

    public void stopDrive()
    {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    public void stopAll()
    {
        stopDrive();
        stopMechanisms();
    }
}
