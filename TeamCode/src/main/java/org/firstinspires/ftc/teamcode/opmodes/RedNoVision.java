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
        return p(55.625, 14.02, 270);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose preloadShot = p(55.625, 16.5, 270);
        Pose garden = p(8.22, 14.52, 270);
        Pose topFlower = p(46.75, 118.75, 90);
        Pose topFlowerIn = p(46.75, 123.18, 90);
        Pose leftSide = p(14.52, 70.75, 180);
        Pose lowMid = p(34.75, 28.75, 90);
        Pose leftStage = p(23.5, 46.75, 180);
        Pose leftFlower = p(19.125, 46.75, 180);
        Pose bottom = p(40.75, 16.75, 90);
        Pose park = p(10.75, 94.75, 90);

        follow(line(start, preloadShot).constant(facing(270)));
        volley();
        turnTo(facing(270));

        follow(curve(preloadShot, p(4.75, 28.75, 0), garden).constant(facing(270)));

        follow(curve(garden, p(28.75, 16.75, 0), p(22.75, 100.75, 0), topFlower)
                .heading(Interpolator.piecewise()
                        .until(0.05, Interpolator.constant(facing(270)))
                        .until(0.2, Interpolator.linear(facing(270), facing(70)))
                        .until(1, Interpolator.linear(facing(70), facing(90)))));
        volley();
        turnTo(facing(90));

        flower(true);
        pushInto(topFlower, topFlowerIn, FLOWER_PICK_MS);
        flower(false);
        follow(line(topFlowerIn, topFlower).constant(facing(90)));
        volley();
        turnTo(facing(225));

        follow(curve(topFlower, p(28.75, 100.75, 0), p(34.75, 70.75, 0), leftSide)
                .heading(Interpolator.piecewise()
                        .until(0.9, Interpolator.tangent)
                        .until(1, Interpolator.linear(facing(200), facing(180)))));

        follow(curve(leftSide, p(34.75, 70.75, 0), lowMid).reverseTangent());

        follow(curve(lowMid, p(34.75, 46.75, 0), leftStage).tangent());
        flower(true);
        pushInto(leftStage, leftFlower, FLOWER_PICK_MS);
        flower(false);

        follow(curve(leftFlower, p(40.75, 46.75, 0), bottom)
                .heading(Interpolator.piecewise()
                        .until(0.2, Interpolator.constant(facing(180)))
                        .until(1, Interpolator.linear(facing(180), facing(90)))));
        volley();
        turnTo(facing(90));

        follow(line(bottom, park).constant(facing(90)));
    }
}
