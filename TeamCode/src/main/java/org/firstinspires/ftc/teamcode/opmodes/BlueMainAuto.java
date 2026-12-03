package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Blue Main Auto", group = "Auto")
public class BlueMainAuto extends MainAuto {
    @Override
    protected boolean red() {
        return false;
    }
}
