package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Red No Vision", group = "Auto")
public class RedNoVision extends PedroAutoBase {
    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected String title() {
        return "Red No Vision";
    }

    @Override
    protected Pose startPose() {
        return p(55.93, 14.52, 270);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose garden = p(7.75, 22.21, 270);
        Pose gardenControl = p(6.52, 46.45, 0);
        Pose out = p(31.93, 22.31, 180);
        Pose flower = p(14.52, 46.5, 180);
        Pose flowerControl = p(28.17, 48.99, 0);
        Pose top = p(42.86, 115.97, 90);
        Pose topControl1 = p(32.69, 49.5, 0);
        Pose topControl2 = p(8.5, 117.8, 0);

        follow(curve(start, gardenControl, garden).constant(facing(270)));
        follow(line(garden, out).linear(facing(270), facing(180)));
        follow(curve(out, flowerControl, flower).constant(facing(180)));
        follow(curve(flower, topControl1, topControl2, top).linear(facing(180), facing(90)));
    }
}
