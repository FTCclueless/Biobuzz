package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Three Tip", group = "Auto")
public class BlueThreeTip extends ThreeTip {
    @Override
    protected boolean red() {
        return false;
    }
}
