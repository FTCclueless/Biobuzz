package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Main Auto Vision", group = "Auto")
public class RedMainAutoVision extends MainAuto {
    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected boolean vision() {
        return true;
    }
}
