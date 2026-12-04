package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Main Auto Vision", group = "Auto")
public class BlueMainAutoVision extends MainAuto {
    @Override
    protected boolean red() {
        return false;
    }

    @Override
    protected boolean vision() {
        return true;
    }
}
