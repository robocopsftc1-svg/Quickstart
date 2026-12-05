package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "TeleOpRed", group = "TeleOp")
public class TeleOpRed extends TeleOpBase
{
    @Override
    protected boolean isBlue()
    {
        return false;
    }
}
