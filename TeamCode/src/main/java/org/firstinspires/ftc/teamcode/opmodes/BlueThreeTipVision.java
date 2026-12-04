package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Three Tip Vision", group = "Auto")
public class BlueThreeTipVision extends ThreeTip {
    @Override
    protected boolean red() {
        return false;
    }

    @Override
    protected boolean vision() {
        return true;
    }
}
