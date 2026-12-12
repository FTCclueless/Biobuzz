package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Config
@Autonomous(name = "2tip", group = "Auto")
public class TwoTip extends PedroAutoBase {
    public static double FULL_INTAKE_AT = 0.8;

    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected String title() {
        return "2tip";
    }

    @Override
    protected Pose startPose() {
        return p(55.625, 11.5625, 270);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose garden = p(7.625, 11.625, 270);
        Pose shot1 = p(35.21441303741066, 23.040101693490698, 270);
        Pose topFlower = p(46.75, 118.75, 90);
        Pose topFlowerIn = p(46.75, 124.875, 90);
        Pose turned = p(46.75, 118.75, 220);
        Pose leftSide = p(12.200230368589743, 47.092033920940175, 180);
        Pose park = p(10.75, 94.75, 90);

        volley();

        go(curve(start, p(4.75, 28.75, 0), garden).constant(facing(270)));

        go(line(garden, shot1).constant(facing(270)));
        volley();

        go(curve(shot1, p(22.75, 100.75, 0), topFlower)
                .heading(Interpolator.piecewise()
                        .until(0.05, Interpolator.constant(facing(270)))
                        .until(0.2, Interpolator.linear(facing(270), facing(70)))
                        .until(1, Interpolator.linear(facing(70), facing(90)))));
        volley();

        flower(true);
        pushInto(topFlower, topFlowerIn, FLOWER_PICK_MS);
        flower(false);
        volley();

        go(line(topFlowerIn, turned).heading(Interpolator.linear(facing(90), facing(220))));

        go(curve(turned, p(19.963174412393165, 102.9550547542735, 0), p(40.30136332752901, 44.496038598812184, 0), leftSide)
                .heading(Interpolator.piecewise()
                        .until(0.95, Interpolator.tangent)
                        .until(1, Interpolator.linear(facing(188), facing(180)))));

        go(curve(leftSide, p(39.83890534443451, 49.303764413738485, 0), park)
                .heading(Interpolator.piecewise()
                        .until(0.3, Interpolator.linear(facing(180), facing(90)))
                        .until(1, Interpolator.constant(facing(90)))));
    }

    private void go(Path path) {
        if (PATHS_ONLY) {
            follow(path);
            return;
        }
        slowIntake();
        follow(path, FULL_INTAKE_AT, this::fullIntake);
    }

    private void slowIntake() {
        robot.intake.transferOnIntake = false;
        robot.intake.slowIntake = true;
        robot.intake.intake();
    }

    private void fullIntake() {
        robot.intake.transferOnIntake = true;
        robot.intake.slowIntake = false;
        robot.intake.intake();
    }
}
