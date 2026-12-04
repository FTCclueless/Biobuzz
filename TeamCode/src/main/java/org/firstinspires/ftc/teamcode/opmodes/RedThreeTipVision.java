package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Three Tip Vision", group = "Auto")
public class RedThreeTipVision extends ThreeTip {
    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected boolean vision() {
        return true;
    }
}
