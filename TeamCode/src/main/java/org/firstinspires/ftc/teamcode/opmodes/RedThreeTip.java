package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Three Tip", group = "Auto")
public class RedThreeTip extends ThreeTip {
    @Override
    protected boolean red() {
        return true;
    }
}
