package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red Main Auto", group = "Auto")
public class RedMainAuto extends MainAuto {
    @Override
    protected boolean red() {
        return true;
    }
}
