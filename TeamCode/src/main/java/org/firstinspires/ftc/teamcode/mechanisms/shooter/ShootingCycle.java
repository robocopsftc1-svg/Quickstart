package org.firstinspires.ftc.teamcode.mechanisms.shooter;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.mechanisms.intake.Intake;

public class ShootingCycle
{
    public enum State
    {
        idle,
        revving,
        feeding,
        resetting
    }

    public static final double spinupS = 1.5;
    public static final double readyMinSpinS = 0.3;
    public static final double readyToleranceFraction = 0.01;
    public static final double readyHoldS = 0.1;
    public static final double readyMaxWaitS = 3.0;
    public static final double intakeLeadS = 0.3;
    public static final double intakeMaxLeadS = 0.5;
    public static final double feedS = 2.0;
    public static final double resetS = 0.2;

    private final Shooter shooter;
    private final Intake intake;
    private final Gate gate;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime readyHoldTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();

    private State state = State.idle;
    private double spinCreditS = 0.0;
    private boolean inBand = false;
    private boolean keepFlywheelOn = false;
    private boolean holdMode = false;
    private boolean gateOpened = false;

    public ShootingCycle(Shooter shooter, Intake intake, Gate gate)
    {
        this.shooter = shooter;
        this.intake = intake;
        this.gate = gate;
    }

    public void setHold(boolean hold)
    {
        holdMode = hold;
    }

    public boolean isHold()
    {
        return holdMode;
    }

    public void setKeepFlywheelOn(boolean keepOn)
    {
        keepFlywheelOn = keepOn;
    }

    public boolean getKeepFlywheelOn()
    {
        return keepFlywheelOn;
    }

    public void start(double flywheelAlreadySpinningS)
    {
        if (state != State.idle)
        {
            return;
        }
        spinCreditS = Math.max(0.0, flywheelAlreadySpinningS);
        inBand = false;
        timer.reset();
        state = State.revving;
    }

    public void cancel()
    {
        if (state == State.revving || state == State.feeding)
        {
            enterResetting();
        }
    }

    public void update()
    {
        switch (state)
        {
            case idle:
                break;

            case revving:
                driveShooter();
                if (gate != null)
                {
                    gate.close();
                }
                if (flywheelReady())
                {
                    timer.reset();
                    intake.setJamProtection(false);
                    gateOpened = false;
                    state = State.feeding;
                }
                break;

            case feeding:
                driveShooter();
                intake.inFull();
                if (!gateOpened && timer.seconds() >= intakeLeadS
                        && (intake.isUpToSpeed() || timer.seconds() >= intakeMaxLeadS))
                {
                    gateOpened = true;
                    feedTimer.reset();
                }
                if (gate != null)
                {
                    if (gateOpened)
                    {
                        gate.open();
                    }
                    else
                    {
                        gate.close();
                    }
                }
                if (!holdMode && gateOpened && feedTimer.seconds() >= feedS)
                {
                    enterResetting();
                }
                break;

            case resetting:
                if (timer.seconds() >= resetS)
                {
                    state = State.idle;
                }
                break;
        }
    }

    public State getState()
    {
        return state;
    }

    public boolean isRunning()
    {
        return state == State.revving || state == State.feeding;
    }

    public boolean isDone()
    {
        return state == State.idle;
    }

    private void driveShooter()
    {
        shooter.shoot();
        shooter.update();
    }

    private boolean flywheelReady()
    {
        double spun = timer.seconds() + spinCreditS;
        if (!shooter.usesVelocityControl())
        {
            return spun >= spinupS;
        }
        if (spun >= spinupS + readyMaxWaitS)
        {
            return true;
        }
        if (spun < readyMinSpinS)
        {
            return false;
        }

        double target = shooter.getTargetTicksPerSec();
        double error = Math.abs(shooter.getVelocityTicksPerSec() - target);
        if (error > readyToleranceFraction * target)
        {
            inBand = false;
            return false;
        }
        if (!inBand)
        {
            inBand = true;
            readyHoldTimer.reset();
        }
        return readyHoldTimer.seconds() >= readyHoldS;
    }

    private void enterResetting()
    {
        intake.setJamProtection(true);
        intake.stop();
        if (!keepFlywheelOn)
        {
            shooter.stopShooter();
        }
        if (gate != null)
        {
            gate.close();
        }
        timer.reset();
        state = State.resetting;
    }
}
