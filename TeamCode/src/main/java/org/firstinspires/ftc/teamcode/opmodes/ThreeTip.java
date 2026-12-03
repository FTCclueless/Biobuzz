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
    protected Pose start() {
        return p(63.50, -19.00, -180);
    }

    @Override
    protected void route() {
        Pose startFirstIntake = start();
        Pose firstintake = p(63.50, -65.50, 0);
        Pose firstintakeControl1 = p(48.55, -68.36, 90);
        Pose second = p(-48.00, -25.25, -180);
        Pose secondControl1 = p(51.04, -44.04, 90);
        Pose secondControl2 = p(-42.10, -47.54, 90);
        Pose secondSegment1Heading = p(-48.00, -25.25, 0);
        Pose secondSegment3Heading = p(-48.00, -25.25, -180);
        Pose firstintakeflower = p(-56.00, -25.25, -180);
        Pose shootfirstflower = p(-48.00, -25.25, -180);
        Pose intakepartner = p(-63.00, -46.00, -90);
        Pose intakepartnerSegment1Start = p(-63.00, -46.00, -180);
        Pose intakepartnerSegment1End = p(-63.00, -46.00, -90);
        Pose intakepartnerSegment2Heading = p(-63.00, -46.00, -90);
        Pose shootpartner = p(54.00, -30.00, 24.56);
        Pose shootpartnerControl1 = p(-47.33, -14.19, 90);
        Pose shootpartnerControl2 = p(-24.14, -65.71, 90);
        Pose shootpartnerSegment1Heading = p(54.00, -30.00, -90);
        Pose flowerintakeflowertwo = p(25.22, -58.00, -90);
        Pose flowerintakeflowertwoControl1 = p(23.26, -34.14, 90);
        Pose shootsecondflower = p(54.00, -30.00, -147.70);
        Pose shootsecondflowerControl1 = p(25.04, -43.16, 90);
        Pose shootsecondflowerControl2 = p(47.28, -34.25, 90);
        Pose point9 = p(-18.00, -60.00, -157.38);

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
