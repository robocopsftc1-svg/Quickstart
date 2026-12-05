package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOpBlue", group = "TeleOp")
public class TeleOpBlue extends TeleOpBase
{
    @Override
    protected boolean isBlue()
    {
        return true;
    }
}
