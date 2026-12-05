package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.ArrayList;
import java.util.List;

public class PowerMonitor
{
    public static final double readPeriodS = 0.1;
    public static final double warningVolts = 8.0;

    private VoltageSensor battery;
    private final List<LynxModule> hubs = new ArrayList<>();
    private final ElapsedTime readTimer = new ElapsedTime();
    private final ElapsedTime runTimer = new ElapsedTime();

    private double volts = 0.0;
    private double lowestVolts = Double.MAX_VALUE;
    private double lowestAtS = 0.0;
    private double amps = 0.0;
    private double peakAmps = 0.0;
    private double peakAtS = 0.0;
    private boolean hasReading = false;

    public PowerMonitor(HardwareMap hardwareMap)
    {
        try
        {
            battery = hardwareMap.voltageSensor.iterator().next();
        }
        catch (Exception e)
        {
            battery = null;
        }
        try
        {
            hubs.addAll(hardwareMap.getAll(LynxModule.class));
        }
        catch (Exception e)
        {
            hubs.clear();
        }
    }

    public void reset()
    {
        runTimer.reset();
        readTimer.reset();
        lowestVolts = Double.MAX_VALUE;
        lowestAtS = 0.0;
        peakAmps = 0.0;
        peakAtS = 0.0;
        hasReading = false;
    }

    public void update()
    {
        if (hasReading && readTimer.seconds() < readPeriodS)
        {
            return;
        }
        readTimer.reset();
        double now = runTimer.seconds();

        if (battery != null)
        {
            double reading = battery.getVoltage();
            if (reading > 1.0)
            {
                volts = reading;
                hasReading = true;
                if (volts < lowestVolts)
                {
                    lowestVolts = volts;
                    lowestAtS = now;
                }
            }
        }

        double total = 0.0;
        for (LynxModule hub : hubs)
        {
            total += hub.getCurrent(CurrentUnit.AMPS);
        }
        amps = total;
        if (amps > peakAmps)
        {
            peakAmps = amps;
            peakAtS = now;
        }
    }

    public double getVolts()
    {
        return volts;
    }

    public double getLowestVolts()
    {
        return hasReading ? lowestVolts : 0.0;
    }

    public double getPeakAmps()
    {
        return peakAmps;
    }

    public void addTelemetry(Telemetry telemetry)
    {
        if (!hasReading)
        {
            telemetry.addData("Power", "no battery reading");
            return;
        }
        telemetry.addData("Battery", "%.2f V now, lowest %.2f V at %.1f s%s", volts, lowestVolts, lowestAtS,
                lowestVolts < warningVolts ? "  <-- DROPPED TOO LOW" : "");
        telemetry.addData("Hub current", "%.1f A now, peak %.1f A at %.1f s", amps, peakAmps, peakAtS);
    }
}
