package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

@Autonomous(name = "Red Three Tip", group = "Auto")
public class RedThreeTip extends PedroAutoBase {
    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected String title() {
        return "Red Three Tip";
    }

    @Override
    protected Pose startPose() {
        return p(53, 8.5, 90);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose garden = p(6.5, 8.5, 270);
        Pose flowerOut = p(46.75, 120, 90);
        Pose flowerIn = p(46.75, 128, 90);
        Pose partner = p(26, 135, 180);
        Pose shootSpot = p(42, 18, 180);
        Pose flowerTwo = p(14, 46.7793, 180);
        Pose park = p(12, 90, 90);

        follow(curve(start, p(3.645, 23.4472, 0), garden).constant(facing(270)));

        follow(curve(garden, p(27.9611, 20.9631, 0), p(24.4649, 114.1009, 0), flowerOut)
                .heading(Interpolator.piecewise()
                        .until(0.1, Interpolator.constant(facing(270)))
                        .until(0.9, Interpolator.tangent)
                        .until(1, Interpolator.constant(facing(90)))));

        flower(true);
        follow(line(flowerOut, flowerIn).constant(facing(90))
                .with(Constants.foresightConfig.maxPathSpeed.at(PUSH_SPEED)));
        pause(FLOWER_PICK_MS);
        flower(false);

        follow(line(flowerIn, flowerOut).constant(facing(90)));
        volley();
        turnTo(facing(90));

        follow(line(flowerOut, partner)
                .heading(Interpolator.piecewise()
                        .until(0.25, Interpolator.linear(facing(90), facing(180)))
                        .until(1, Interpolator.constant(facing(180)))));

        follow(curve(partner, p(57.8078, 119.3271, 0), p(6.2866, 96.1377, 0), shootSpot)
                .heading(Interpolator.piecewise()
                        .until(0.15, Interpolator.constant(facing(180)))
                        .until(1, Interpolator.tangent)));
        volley();
        turnTo(facing(180));

        follow(curve(shootSpot, p(37.8641, 48.7395, 0), flowerTwo).constant(facing(180)), 0.7, () -> {
            if (!PATHS_ONLY) robot.intake.enterFlower();
        });
        flower(true);
        pause(FLOWER_PICK_MS);
        flower(false);

        follow(curve(flowerTwo, p(28.845, 46.9573, 0), p(37.7541, 24.7166, 0), shootSpot).reverseTangent());
        volley();
        turnTo(facing(112.6));

        follow(line(shootSpot, park).tangent());
    }
}
