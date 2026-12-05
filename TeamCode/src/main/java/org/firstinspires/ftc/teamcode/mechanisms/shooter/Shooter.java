package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.VelocityController;

public class Shooter
{
    public enum State
    {
        off,
        spinningUp,
        holding
    }

    public static final double spinupExitFraction = 0.9;
    public static final double shooterBaseRpm = 2462.0;
    public static final double spinupPower = 0.75;
    public static final double[] shotDistancesIn = {60.0, 100.0};
    public static final double[] shotRpms = {shooterBaseRpm, shooterBaseRpm};
    public static final double maxSpeedFraction = 0.95;
    public static final double counterRollerPower = 0.65;
    public static final double counterKs = 0.0625;
    public static final double counterMaxTicksPerSec = 2523.0;
    public static final double counterKp = 0.00005;
    public static final double counterKd = 0.0;
    public static final double ticksPerRev = 28.0;
    public static final boolean useVoltageComp = true;
    public static final double nominalBatteryV = 12.9;
    public static final double batteryFilterS = 1.0;
    public static final double batteryReadPeriodS = 0.1;
    public static final double batteryScaleMin = 0.85;
    public static final double batteryScaleMax = 1.05;
    public static final double batteryUpdateBand = 0.05;

    public static final double counterNominalBatteryV = 13.2;

    public static final double feedforwardKs = 0.0786;
    public static final double defaultMaxTicksPerSec = 2553.0;
    public static final double shooterSpeedFraction = shooterBaseRpm * ticksPerRev / 60.0 / defaultMaxTicksPerSec;
    public static final double defaultFeedbackKp = 0.00162;
    public static final double defaultFeedbackKd = 0.0;

    private static final double encoderCheckS = 0.8;
    private static final double encoderMinTicksPerSec = 0.8;
    private static final double velocityFilter = 0.3;
    private static final double minControlDtS = 0.005;
    private static final double maxControlDtS = 0.1;

    private static final DcMotorSimple.Direction shooterDriverDirection = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction counterRollerDirection = DcMotorSimple.Direction.FORWARD;

    private DcMotor shooterDriver;
    private DcMotorEx shooterEx;
    private DcMotor counterRoller;
    private DcMotorEx counterEx = null;
    private final VelocityController counterController = new VelocityController(counterKs, counterMaxTicksPerSec, counterKp, counterKd);
    private final ElapsedTime counterClock = new ElapsedTime();
    private double counterLowSpeedS = 0.0;
    private boolean counterEncoderFailed = false;
    private boolean counterSteady = false;
    private ElapsedTime spinTimer = new ElapsedTime();
    private ElapsedTime controlTimer = new ElapsedTime();
    private boolean spinning = false;
    private State state = State.off;
    private boolean speedControl = true;
    private boolean controlStarted = false;
    private double maxTicksPerSec = defaultMaxTicksPerSec;
    private double targetRpm = shooterBaseRpm;
    private double speedTrimRpm = 0.0;
    private double counterPower = counterRollerPower;
    private double feedbackKp = defaultFeedbackKp;
    private double feedbackKd = defaultFeedbackKd;
    private double filteredVelocity = 0.0;
    private VoltageSensor batterySensor = null;
    private ElapsedTime batteryTimer = new ElapsedTime();
    private double batteryFiltered = 0.0;
    private double lastShooterPower = Double.NaN;
    private double lastCounterPower = Double.NaN;

    public Shooter(HardwareMap hardwareMap)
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

        shooterDriver = hardwareMap.get(DcMotor.class, HardwareNames.shooterDriver);
        shooterDriver.setDirection(shooterDriverDirection);
        shooterDriver.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterDriver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooterDriver.setPower(0.0);

        if (shooterDriver instanceof DcMotorEx)
        {
            shooterEx = (DcMotorEx) shooterDriver;
        }
        else
        {
            shooterEx = null;
        }

        counterRoller = null;
        try
        {
            counterRoller = hardwareMap.get(DcMotor.class, HardwareNames.shooterCounter);
            counterRoller.setDirection(counterRollerDirection);
            counterRoller.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            counterRoller.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            counterRoller.setPower(0.0);
            if (counterRoller instanceof DcMotorEx)
            {
                counterEx = (DcMotorEx) counterRoller;
            }
        }
        catch (Exception e)
        {
            counterRoller = null;
        }
    }

    public boolean hasCounterRoller()
    {
        return counterRoller != null;
    }

    public void shoot()
    {
        if (!spinning)
        {
            spinning = true;
            state = State.spinningUp;
            controlStarted = false;
            spinTimer.reset();
            controlTimer.reset();
            filteredVelocity = getVelocityTicksPerSec();
            shooterDriver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        driveAtTarget();
        driveCounter();
    }

    public void update()
    {
        if (!spinning)
        {
            return;
        }
        if (speedControl && spinTimer.seconds() > encoderCheckS)
        {
            if (getVelocityTicksPerSec() < encoderMinTicksPerSec)
            {
                speedControl = false;
            }
        }
        driveAtTarget();
        driveCounter();
    }

    private void driveCounter()
    {
        if (counterRoller == null)
        {
            return;
        }
        if (!isCounterVelocityControlled())
        {
            writeCounter(counterPower);
            return;
        }

        double measured = counterEx.getVelocity();
        double dt = counterClock.seconds();
        if (dt < minControlDtS)
        {
            return;
        }
        counterClock.reset();
        dt = Math.min(dt, maxControlDtS);

        if (counterPower >= 0.3 && Math.abs(measured) < encoderMinTicksPerSec)
        {
            counterLowSpeedS += dt;
            if (counterLowSpeedS >= encoderCheckS)
            {
                counterEncoderFailed = true;
                writeCounter(counterPower);
                return;
            }
        }
        else
        {
            counterLowSpeedS = 0.0;
        }
        double counterTarget = counterPower * counterController.getMaxTicksPerSec();
        double counterScale = batteryScale(counterSteady, counterNominalBatteryV);
        counterSteady = counterTarget > 0.0 && Math.abs(counterTarget - measured) <= batteryUpdateBand * counterTarget;
        writeCounter(counterController.calculate(counterTarget, measured, dt, counterScale));
    }

    private void driveAtTarget()
    {
        if (!usesVelocityControl())
        {
            state = State.holding;
            writeShooter(getEffectiveFraction());
            return;
        }

        double dt = controlTimer.seconds();
        if (controlStarted && dt < minControlDtS)
        {
            return;
        }
        controlStarted = true;
        dt = Math.min(Math.max(dt, minControlDtS), maxControlDtS);
        controlTimer.reset();

        double raw = getVelocityTicksPerSec();
        double previous = filteredVelocity;
        filteredVelocity = previous + velocityFilter * (raw - previous);
        double acceleration = (filteredVelocity - previous) / dt;

        double target = getTargetTicksPerSec();
        if (state == State.spinningUp)
        {
            if (filteredVelocity < spinupExitFraction * target)
            {
                writeShooter(spinupPower);
                return;
            }
            state = State.holding;
        }
        double kV = (1.0 - feedforwardKs) / maxTicksPerSec;
        double error = target - filteredVelocity;

        double scale = batteryScale(Math.abs(error) <= batteryUpdateBand * target, nominalBatteryV);
        double power = scale * (feedforwardKs + kV * target) + feedbackKp * error - feedbackKd * acceleration;
        power = Math.max(0.0, Math.min(1.0, power));
        writeShooter(power);
    }

    private double batteryScale(boolean steady, double nominalV)
    {
        if (!useVoltageComp || batterySensor == null)
        {
            return 1.0;
        }
        if (batteryFiltered <= 0.0 || (steady && batteryTimer.seconds() >= batteryReadPeriodS))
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
        return Math.max(batteryScaleMin, Math.min(batteryScaleMax, nominalV / batteryFiltered));
    }

    public double getBatteryVoltage()
    {
        return batteryFiltered;
    }

    private void writeShooter(double power)
    {
        if (power == lastShooterPower)
        {
            return;
        }
        lastShooterPower = power;
        shooterDriver.setPower(power);
    }

    private void writeCounter(double power)
    {
        if (counterRoller == null || power == lastCounterPower)
        {
            return;
        }
        lastCounterPower = power;
        counterRoller.setPower(power);
    }

    public boolean usesVelocityControl()
    {
        return shooterEx != null && speedControl && maxTicksPerSec > 0.0;
    }

    public static double fractionToRpm(double fraction)
    {
        return fraction * defaultMaxTicksPerSec / ticksPerRev * 60.0;
    }

    public static double rpmToTicksPerSec(double rpm)
    {
        return rpm * ticksPerRev / 60.0;
    }

    public double getTargetTicksPerSec()
    {
        double target = rpmToTicksPerSec(targetRpm + speedTrimRpm);
        double top = maxSpeedFraction * maxTicksPerSec;
        return Math.max(0.0, Math.min(top, target));
    }

    public double getTargetRpm()
    {
        return getTargetTicksPerSec() / ticksPerRev * 60.0;
    }

    public double getBaseRpm()
    {
        return targetRpm;
    }

    public double getEffectiveFraction()
    {
        if (maxTicksPerSec <= 0.0)
        {
            return shooterSpeedFraction;
        }
        return getTargetTicksPerSec() / maxTicksPerSec;
    }

    public void adjustSpeedTrim(double deltaRpm)
    {
        double top = maxSpeedFraction * maxTicksPerSec / ticksPerRev * 60.0;
        double trim = speedTrimRpm + deltaRpm;
        speedTrimRpm = Math.max(-targetRpm, Math.min(top - targetRpm, trim));
    }

    public void resetSpeedTrim()
    {
        speedTrimRpm = 0.0;
    }

    public double getSpeedTrimRpm()
    {
        return speedTrimRpm;
    }

    public void setTargetRpm(double rpm)
    {
        double top = maxSpeedFraction * maxTicksPerSec / ticksPerRev * 60.0;
        if (maxTicksPerSec <= 0.0)
        {
            top = fractionToRpm(maxSpeedFraction);
        }
        targetRpm = Math.max(0.0, Math.min(top, rpm));
    }

    public void setTargetFraction(double fraction)
    {
        double clamped = Math.max(0.0, Math.min(maxSpeedFraction, fraction));
        if (maxTicksPerSec > 0.0)
        {
            targetRpm = clamped * maxTicksPerSec / ticksPerRev * 60.0;
        }
        else
        {
            targetRpm = fractionToRpm(clamped);
        }
    }

    public double getTargetFraction()
    {
        if (maxTicksPerSec <= 0.0)
        {
            return shooterSpeedFraction;
        }
        return rpmToTicksPerSec(targetRpm) / maxTicksPerSec;
    }

    public void setCounterPower(double power)
    {
        counterPower = Math.max(0.0, Math.min(1.0, power));
        if (spinning)
        {
            driveCounter();
        }
    }

    public void setCounterVelocityGains(double kS, double maxTicksPerSec, double kP, double kD)
    {
        counterController.setGains(kS, maxTicksPerSec, kP, kD);
    }

    public boolean isCounterVelocityControlled()
    {
        return counterEx != null && counterController.getMaxTicksPerSec() > 0.0 && !counterEncoderFailed;
    }

    public void setCounterRawPower(double power)
    {
        counterController.reset();
        writeCounter(power);
    }

    public double getCounterVelocityTicksPerSec()
    {
        if (counterEx == null)
        {
            return 0.0;
        }
        return counterEx.getVelocity();
    }

    public double getCounterPower()
    {
        return counterPower;
    }

    public void setDistance(double distanceIn)
    {
        if (distanceIn < 0.0 || shotDistancesIn.length == 0 || shotDistancesIn.length != shotRpms.length)
        {
            targetRpm = shooterBaseRpm;
            return;
        }
        int last = shotDistancesIn.length - 1;
        if (distanceIn <= shotDistancesIn[0])
        {
            setTargetRpm(shotRpms[0]);
            return;
        }
        if (distanceIn >= shotDistancesIn[last])
        {
            setTargetRpm(shotRpms[last]);
            return;
        }
        for (int i = 0; i < last; i++)
        {
            double lo = shotDistancesIn[i];
            double hi = shotDistancesIn[i + 1];
            if (distanceIn >= lo && distanceIn <= hi)
            {
                double t = (distanceIn - lo) / (hi - lo);
                setTargetRpm(shotRpms[i] + t * (shotRpms[i + 1] - shotRpms[i]));
                return;
            }
        }
    }

    public void setMaxTicksPerSec(double value)
    {
        maxTicksPerSec = value;
        if (spinning)
        {
            driveAtTarget();
        }
    }

    public void setFeedback(double kP, double kD)
    {
        feedbackKp = kP;
        feedbackKd = kD;
    }

    public double getFeedbackKp()
    {
        return feedbackKp;
    }

    public double getFeedbackKd()
    {
        return feedbackKd;
    }

    public double getMaxTicksPerSec()
    {
        return maxTicksPerSec;
    }

    public State getState()
    {
        return state;
    }

    public boolean isSpinningUp()
    {
        return state == State.spinningUp;
    }

    public boolean isHolding()
    {
        return state == State.holding;
    }

    public boolean isOn()
    {
        return spinning;
    }

    public void spinFullPower()
    {
        spinning = false;
        state = State.off;
        shooterDriver.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        lastShooterPower = Double.NaN;
        writeShooter(1.0);
    }

    public void setRawPower(double power)
    {
        spinning = false;
        state = State.off;
        if (shooterDriver.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER)
        {
            shooterDriver.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            lastShooterPower = Double.NaN;
        }
        writeShooter(power);
    }

    public boolean isSpeedControlled()
    {
        return speedControl;
    }

    public void stopShooter()
    {
        spinning = false;
        state = State.off;
        writeShooter(0.0);
        writeCounter(0.0);
        counterController.reset();
        counterLowSpeedS = 0.0;
    }

    public void stopAll()
    {
        stopShooter();
    }

    public double getShooterPower()
    {
        return shooterDriver.getPower();
    }

    public double getVelocityTicksPerSec()
    {
        if (shooterEx == null)
        {
            return 0.0;
        }
        return Math.abs(shooterEx.getVelocity());
    }

    public double getRpm()
    {
        return getVelocityTicksPerSec() / ticksPerRev * 60.0;
    }
}
