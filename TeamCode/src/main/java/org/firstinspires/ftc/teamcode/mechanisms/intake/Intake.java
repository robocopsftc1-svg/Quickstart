package org.firstinspires.ftc.teamcode.mechanisms.intake;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.VelocityController;

public class Intake
{
    public static final double defaultIntakePower  = 1.0;
    public static final double defaultReversePower = 1.0;
    public static final double defaultRampTimeS = 0.08;

    public static final double intakeKs = 0.0067;
    public static final double intakeMaxTicksPerSec = 2822.0;
    public static final double intakeKp = 0.00003;
    public static final double intakeKd = 0.0;
    private static final double controlMinDtS = 0.005;

    public static final boolean useVoltageComp = true;
    public static final double nominalBatteryV = 13.3;
    public static final double batteryFilterS = 1.0;
    public static final double batteryReadPeriodS = 0.1;
    public static final double batteryScaleMin = 0.85;
    public static final double batteryScaleMax = 1.0;
    public static final double batteryUpdateBand = 0.05;
    private static final double encoderCheckS = 0.8;
    private static final double encoderMinTicksPerSec = 0.8;
    private static final double encoderCheckMinSpeed = 0.3;
    private static final double maxStepTimeS = 0.1;

    public static final double jamCurrentAmps = 0.0;
    public static final double jamDetectS = 0.3;
    public static final double jamReverseS = 0.4;
    public static final double jamCooldownS = 1.0;
    private static final double currentReadPeriodS = 0.1;
    private static final double rampDoneMargin = 0.05;

    public static final double speedReadyFraction = 0.9;
    public static final double speedCheckPeriodS = 0.03;
    public static final double speedStableFraction = 0.03;
    public static final double speedMinTicksPerSec = 50.0;
    private static final int speedStableChecks = 2;

    private static final DcMotorSimple.Direction innerDirection    = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction outerDirection    = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction transferDirection = DcMotorSimple.Direction.FORWARD;

    private static class Stage
    {
        private DcMotor[] motors;
        private DcMotorEx lead = null;
        private VelocityController controller = null;
        private double power = 0.0;
        private double target = 0.0;
        private double lastWritten = Double.NaN;
        private double lowSpeedS = 0.0;
        private boolean encoderFailed = false;
        private boolean steady = false;
        private ElapsedTime clock = new ElapsedTime();
        private ElapsedTime controlClock = new ElapsedTime();

        Stage(DcMotor[] motors)
        {
            this.motors = motors;
        }

        void attach(DcMotorEx leadMotor, VelocityController velocityController)
        {
            lead = leadMotor;
            controller = velocityController;
        }

        boolean velocityControlled()
        {
            return lead != null && controller != null && controller.getMaxTicksPerSec() > 0.0 && !encoderFailed;
        }

        void setTarget(double t)
        {
            if (t == 0.0)
            {
                stop();
            }
            else
            {
                target = t;
            }
        }

        void snap()
        {
            if (target != 0.0 && power != target)
            {
                power = target;
                if (!velocityControlled())
                {
                    writePower(target);
                }
            }
        }

        void stop()
        {
            target = 0.0;
            clock.reset();
            lowSpeedS = 0.0;
            if (controller != null)
            {
                controller.reset();
            }
            apply(0.0);
        }

        void update(double rampTimeS, double feedforwardScale)
        {
            double dt = Math.min(clock.seconds(), maxStepTimeS);
            clock.reset();

            if (target == 0.0)
            {
                steady = false;
                apply(0.0);
                return;
            }

            double step = dt / rampTimeS;
            double next = power;
            if (next < target)
            {
                next = Math.min(target, next + step);
            }
            else if (next > target)
            {
                next = Math.max(target, next - step);
            }
            power = next;

            if (velocityControlled())
            {
                double measured = lead.getVelocity();
                if (Math.abs(next) >= encoderCheckMinSpeed && Math.abs(measured) < encoderMinTicksPerSec)
                {
                    lowSpeedS += dt;
                    if (lowSpeedS >= encoderCheckS)
                    {
                        encoderFailed = true;
                    }
                }
                else
                {
                    lowSpeedS = 0.0;
                }
                double speedTarget = next * controller.getMaxTicksPerSec();
                steady = Math.abs(speedTarget - measured) <= batteryUpdateBand * Math.abs(speedTarget);
                if (!encoderFailed)
                {
                    double controlDt = controlClock.seconds();
                    if (controlDt >= controlMinDtS)
                    {
                        controlClock.reset();
                        writePower(controller.calculate(speedTarget, measured, Math.min(controlDt, maxStepTimeS), feedforwardScale));
                    }
                    return;
                }
            }
            writePower(next);
        }

        void apply(double p)
        {
            power = p;
            writePower(p);
        }

        void writePower(double p)
        {
            if (p == lastWritten)
            {
                return;
            }
            lastWritten = p;
            for (int i = 0; i < motors.length; i++)
            {
                motors[i].setPower(p);
            }
        }
    }

    private double intakePower = defaultIntakePower;
    private double reversePower = defaultReversePower;
    private double rampTimeS = defaultRampTimeS;

    private DcMotor inner;
    private DcMotor outer;
    private DcMotor transfer;
    private Stage innerStage;
    private Stage outerStage;

    private DcMotorEx innerEx = null;
    private DcMotorEx outerEx = null;
    private final ElapsedTime currentTimer = new ElapsedTime();
    private final ElapsedTime jamTimer = new ElapsedTime();
    private final ElapsedTime reverseTimer = new ElapsedTime();
    private final ElapsedTime cooldownTimer = new ElapsedTime();
    private boolean reversing = false;
    private boolean jamProtection = true;
    private boolean wasRunning = false;
    private double currentAmps = 0.0;
    private double innerAmps = 0.0;
    private double outerAmps = 0.0;
    private boolean readInnerNext = true;
    private final ElapsedTime speedTimer = new ElapsedTime();
    private double lastSpeed = 0.0;
    private int stableChecks = 0;
    private double peakAmps = 0.0;
    private int jamCount = 0;
    private VoltageSensor batterySensor = null;
    private final ElapsedTime batteryTimer = new ElapsedTime();
    private double batteryFiltered = 0.0;
    private double lastScale = 1.0;

    public Intake(HardwareMap hardwareMap)
    {
        try
        {
            batterySensor = hardwareMap.voltageSensor.iterator().next();
            double resting = batterySensor.getVoltage();
            if (resting > 1.0)
            {
                batteryFiltered = resting;
            }
        }
        catch (Exception e)
        {
            batterySensor = null;
        }

        inner = hardwareMap.get(DcMotor.class, HardwareNames.intakeLeft);

        outer = null;
        try
        {
            outer = hardwareMap.get(DcMotor.class, HardwareNames.intakeRight);
        }
        catch (Exception e)
        {
            outer = null;
        }

        transfer = null;
        try
        {
            transfer = hardwareMap.get(DcMotor.class, HardwareNames.transfer);
        }
        catch (Exception e)
        {
            transfer = null;
        }

        inner.setDirection(innerDirection);
        if (outer != null)
        {
            outer.setDirection(outerDirection);
        }
        if (transfer != null)
        {
            transfer.setDirection(transferDirection);
        }

        setupMotor(inner);
        if (outer != null)
        {
            setupMotor(outer);
        }
        if (transfer != null)
        {
            setupMotor(transfer);
        }

        if (transfer != null)
        {
            innerStage = new Stage(new DcMotor[] {inner, transfer});
        }
        else
        {
            innerStage = new Stage(new DcMotor[] {inner});
        }
        if (outer != null)
        {
            outerStage = new Stage(new DcMotor[] {outer});
        }
        else
        {
            outerStage = new Stage(new DcMotor[0]);
        }

        if (inner instanceof DcMotorEx)
        {
            innerEx = (DcMotorEx) inner;
        }
        if (outer instanceof DcMotorEx)
        {
            outerEx = (DcMotorEx) outer;
        }

        innerStage.attach(innerEx, new VelocityController(intakeKs, intakeMaxTicksPerSec, intakeKp, intakeKd));
        outerStage.attach(outerEx, new VelocityController(intakeKs, intakeMaxTicksPerSec, intakeKp, intakeKd));
    }

    private void setupMotor(DcMotor motor)
    {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0.0);
    }

    public void control(boolean innerButton, boolean outerButton, boolean reverseButton)
    {
        if (reverseButton)
        {
            innerStage.setTarget(-reversePower);
            outerStage.setTarget(-reversePower);
        }
        else if (innerButton && outerButton)
        {
            innerStage.stop();
            outerStage.stop();
        }
        else
        {
            double innerTarget = 0.0;
            if (innerButton)
            {
                innerTarget = intakePower;
            }
            double outerTarget = 0.0;
            if (outerButton)
            {
                outerTarget = intakePower;
            }
            innerStage.setTarget(innerTarget);
            outerStage.setTarget(outerTarget);
        }
        update();
    }

    public void in()
    {
        innerStage.setTarget(intakePower);
        outerStage.setTarget(intakePower);
        update();
    }

    public void inFull()
    {
        innerStage.setTarget(intakePower);
        outerStage.setTarget(intakePower);
        innerStage.snap();
        outerStage.snap();
        update();
    }

    public boolean isUpToSpeed()
    {
        if (!forwardRequested() || reversing)
        {
            stableChecks = 0;
            return false;
        }
        if (!rampDone())
        {
            stableChecks = 0;
            return false;
        }
        if (innerEx == null || innerStage.encoderFailed)
        {
            return true;
        }
        double speed = Math.abs(innerEx.getVelocity());
        double max = 0.0;
        if (innerStage.controller != null)
        {
            max = innerStage.controller.getMaxTicksPerSec();
        }
        if (max > 0.0)
        {
            double fraction = Math.max(0.0, (intakePower - intakeKs) / (1.0 - intakeKs));

            double reachable = Math.min(1.0, 1.0 / lastScale);
            return speed >= speedReadyFraction * fraction * max * reachable;
        }
        if (speedTimer.seconds() >= speedCheckPeriodS)
        {
            speedTimer.reset();
            if (speed >= speedMinTicksPerSec && Math.abs(speed - lastSpeed) <= speedStableFraction * speed)
            {
                stableChecks++;
            }
            else
            {
                stableChecks = 0;
            }
            lastSpeed = speed;
        }
        return stableChecks >= speedStableChecks;
    }

    public void out()
    {
        innerStage.setTarget(-reversePower);
        outerStage.setTarget(-reversePower);
        update();
    }

    public void stop()
    {
        innerStage.stop();
        outerStage.stop();
    }

    public void update()
    {
        if (reversing)
        {
            continueReverse();
            return;
        }
        double scale = batteryScale(innerStage.steady || outerStage.steady);
        lastScale = scale;
        innerStage.update(rampTimeS, scale);
        outerStage.update(rampTimeS, scale);
        checkJam();
    }

    private double batteryScale(boolean steadyNow)
    {
        if (!useVoltageComp || batterySensor == null)
        {
            return 1.0;
        }
        if (batteryFiltered <= 0.0 || (steadyNow && batteryTimer.seconds() >= batteryReadPeriodS))
        {
            double reading = batterySensor.getVoltage();
            if (reading > 1.0)
            {
                if (batteryFiltered <= 0.0)
                {
                    batteryFiltered = reading;
                }
                else
                {
                    double alpha = Math.min(1.0, batteryReadPeriodS / batteryFilterS);
                    batteryFiltered += alpha * (reading - batteryFiltered);
                }
            }
            batteryTimer.reset();
        }
        if (batteryFiltered <= 0.0)
        {
            return 1.0;
        }
        return Math.max(batteryScaleMin, Math.min(batteryScaleMax, nominalBatteryV / batteryFiltered));
    }

    public double getBatteryVoltage()
    {
        return batteryFiltered;
    }

    public void setIntakePower(double power)
    {
        intakePower = Math.max(0.0, Math.min(1.0, power));
    }

    public double getIntakePower()
    {
        return intakePower;
    }

    public void setReversePower(double power)
    {
        reversePower = Math.max(0.0, Math.min(1.0, power));
    }

    public double getReversePower()
    {
        return reversePower;
    }

    public void setRampTime(double seconds)
    {
        rampTimeS = Math.max(0.01, seconds);
    }

    public double getRampTime()
    {
        return rampTimeS;
    }

    public void setVelocityGains(double kS, double maxTicksPerSec, double kP, double kD)
    {
        if (innerStage.controller != null)
        {
            innerStage.controller.setGains(kS, maxTicksPerSec, kP, kD);
        }
        if (outerStage.controller != null)
        {
            outerStage.controller.setGains(kS, maxTicksPerSec, kP, kD);
        }
    }

    public boolean isVelocityControlled()
    {
        return innerStage.velocityControlled();
    }

    public double getInnerVelocityTicksPerSec()
    {
        if (innerEx == null)
        {
            return 0.0;
        }
        return innerEx.getVelocity();
    }

    public void setJamProtection(boolean enabled)
    {
        jamProtection = enabled;
        jamTimer.reset();
    }

    public boolean isClearingJam()
    {
        return reversing;
    }

    public int getJamCount()
    {
        return jamCount;
    }

    public double getCurrentAmps()
    {
        return currentAmps;
    }

    public double getPeakCurrentAmps()
    {
        return peakAmps;
    }

    private boolean forwardRequested()
    {
        return innerStage.target > 0.0 || outerStage.target > 0.0;
    }

    private boolean rampDone()
    {
        boolean done = true;
        if (innerStage.target > 0.0 && innerStage.power < innerStage.target - rampDoneMargin)
        {
            done = false;
        }
        if (outerStage.target > 0.0 && outerStage.power < outerStage.target - rampDoneMargin)
        {
            done = false;
        }
        return done;
    }

    private double readCurrentAmps()
    {
        boolean readInner = innerEx != null && (outerEx == null || readInnerNext);
        if (readInner)
        {
            innerAmps = innerEx.getCurrent(CurrentUnit.AMPS);
        }
        else if (outerEx != null)
        {
            outerAmps = outerEx.getCurrent(CurrentUnit.AMPS);
        }
        readInnerNext = !readInnerNext;
        return Math.max(innerAmps, outerAmps);
    }

    private void checkJam()
    {
        if (!forwardRequested())
        {
            wasRunning = false;
            jamTimer.reset();
            return;
        }
        if (!wasRunning)
        {
            wasRunning = true;
            peakAmps = 0.0;
            currentTimer.reset();
            jamTimer.reset();
            return;
        }
        if (currentTimer.seconds() < currentReadPeriodS)
        {
            return;
        }
        currentTimer.reset();

        currentAmps = readCurrentAmps();
        boolean steady = rampDone();
        if (steady)
        {
            peakAmps = Math.max(peakAmps, currentAmps);
        }

        boolean jammed = jamCurrentAmps > 0.0
                && jamProtection
                && steady
                && cooldownTimer.seconds() >= jamCooldownS
                && currentAmps >= jamCurrentAmps;
        if (!jammed)
        {
            jamTimer.reset();
            return;
        }
        if (jamTimer.seconds() >= jamDetectS)
        {
            reversing = true;
            jamCount++;
            reverseTimer.reset();
            innerStage.apply(-reversePower);
            outerStage.apply(-reversePower);
        }
    }

    private void continueReverse()
    {
        if (!forwardRequested() || reverseTimer.seconds() >= jamReverseS)
        {
            reversing = false;
            innerStage.apply(0.0);
            outerStage.apply(0.0);
            innerStage.clock.reset();
            outerStage.clock.reset();
            cooldownTimer.reset();
            jamTimer.reset();
            return;
        }
        innerStage.apply(-reversePower);
        outerStage.apply(-reversePower);
    }

    public double getInnerPower()
    {
        return innerStage.power;
    }

    public double getOuterPower()
    {
        return outerStage.power;
    }

    public boolean hasOuter()
    {
        return outer != null;
    }

    public boolean hasTransfer()
    {
        return transfer != null;
    }

    public double getPower()
    {
        double a = innerStage.power;
        double b = outerStage.power;
        if (Math.abs(a) >= Math.abs(b))
        {
            return a;
        }
        return b;
    }

    public void setPowers(double innerPower, double outerPower)
    {
        innerStage.target = 0.0;
        outerStage.target = 0.0;
        innerStage.apply(innerPower);
        outerStage.apply(outerPower);
    }
}
