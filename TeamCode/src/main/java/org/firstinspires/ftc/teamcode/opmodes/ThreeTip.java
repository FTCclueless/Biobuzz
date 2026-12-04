package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

public abstract class ThreeTip extends PedroAutoBase {
    @Override
    protected String title() {
        return (red() ? "Red" : "Blue") + " Three Tip";
    }

    @Override
    protected Pose startPose() {
        return p(53, 8.5, 90);
    }

    @Override
    protected void route() {
        Pose startFirstIntake = startPose();
        Pose firstintake = p(6.5, 8.5, 270);
        Pose firstintakeControl1 = p(3.645, 23.4472, 0);
        Pose second = p(46.75, 120, 90);
        Pose secondControl1 = p(27.9611, 20.9631, 0);
        Pose secondControl2 = p(24.4649, 114.1009, 0);
        Pose secondSegment1Heading = p(46.75, 120, 270);
        Pose secondSegment3Heading = p(46.75, 120, 90);
        Pose firstintakeflower = p(46.75, 128, 90);
        Pose shootfirstflower = p(46.75, 120, 90);
        Pose intakepartner = p(26, 135, 180);
        Pose intakepartnerSegment1Start = p(26, 135, 90);
        Pose intakepartnerSegment1End = p(26, 135, 180);
        Pose intakepartnerSegment2Heading = p(26, 135, 180);
        Pose shootpartner = p(42, 18, -65.4369);
        Pose shootpartnerControl1 = p(57.8078, 119.3271, 0);
        Pose shootpartnerControl2 = p(6.2866, 96.1377, 0);
        Pose shootpartnerSegment1Heading = p(42, 18, 180);
        Pose flowerintakeflowertwo = p(14, 46.7793, 180);
        Pose flowerintakeflowertwoControl1 = p(37.8641, 48.7395, 0);
        Pose shootsecondflower = p(42, 18, 122.2989);
        Pose shootsecondflowerControl1 = p(28.845, 46.9573, 0);
        Pose shootsecondflowerControl2 = p(37.7541, 24.7166, 0);
        Pose point9 = p(12, 90, 112.6199);

        follow(curve(startFirstIntake, firstintakeControl1, firstintake).constant(firstintake));
        follow(curve(firstintake, secondControl1, secondControl2, second).heading(Interpolator.piecewise()
                .until(0.1, Interpolator.constant(secondSegment1Heading))
                .until(0.9, Interpolator.tangent)
                .until(1, Interpolator.constant(secondSegment3Heading))));
        volley();
        flower(true);
        follow(line(second, firstintakeflower).constant(firstintakeflower));
        pause(FLOWER_PICK_MS);
        flower(false);
        follow(line(firstintakeflower, shootfirstflower).constant(shootfirstflower));
        volley();
        follow(line(shootfirstflower, intakepartner).heading(Interpolator.piecewise()
                .until(0.25, Interpolator.linear(intakepartnerSegment1Start, intakepartnerSegment1End))
                .until(1, Interpolator.constant(intakepartnerSegment2Heading))));
        follow(curve(intakepartner, shootpartnerControl1, shootpartnerControl2, shootpartner).heading(Interpolator.piecewise()
                .until(0.15, Interpolator.constant(shootpartnerSegment1Heading))
                .until(1, Interpolator.tangent)));
        volley();
        flower(true);
        follow(curve(shootpartner, flowerintakeflowertwoControl1, flowerintakeflowertwo).constant(flowerintakeflowertwo));
        pause(FLOWER_PICK_MS);
        flower(false);
        follow(curve(flowerintakeflowertwo, shootsecondflowerControl1, shootsecondflowerControl2, shootsecondflower).reverseTangent());
        volley();
        intakeOff();
        follow(line(shootsecondflower, point9).tangent());
    }
}
