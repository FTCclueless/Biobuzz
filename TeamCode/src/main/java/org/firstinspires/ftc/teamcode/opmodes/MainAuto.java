package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public abstract class MainAuto extends PedroAutoBase {
    @Override
    protected String title() {
        return (red() ? "Red" : "Blue") + " Main Auto";
    }

    @Override
    protected Pose startPose() {
        return p(53.7208, 6.987, 180);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose path1 = p(9.7727, 6.8604, 180);
        Pose point2 = p(44, 120, 90);
        Pose point2Control1 = p(24.7316, 119.4939, 0);
        Pose point3 = p(44, 129.5, 90);
        Pose point4 = p(47, 118, 104.0362);
        Pose point5Start = p(47, 118, 90);
        Pose point5 = p(8, 125, 270);
        Pose point6 = p(8, 96.2532, -89.9939);
        Pose point7 = p(47, 118, 270);
        Pose point8Start = p(47, 118, 270);
        Pose point8 = p(20, 47, 180);
        Pose point8Control1 = p(26.2327, 111.1937, 0);
        Pose point9 = p(13.5, 47, 180);
        Pose point10 = p(53.5832, 18.1231, 142.4633);
        Pose point11 = p(9.1919, 97, 88.1687);
        Pose point11Control1 = p(7.3047, 37.9727, 0);

        volley();
        follow(line(start, path1).constant(path1).with(Constants.foresightConfig.maxPathSpeed.at(0.35)));
        pause(250);
        follow(curve(path1, point2Control1, point2).constant(point2));
        flower(true);
        pause(350);
        volley();
        flower(true);
        follow(line(point2, point3).constant(point3));
        pause(800);
        volley();
        follow(line(point3, point4).reverseTangent());
        flower(false);
        follow(line(point5Start, point5).linear(point5Start, point5));
        follow(line(point5, point6).tangent().with(Constants.foresightConfig.maxPathSpeed.at(0.25)));
        follow(line(point6, point7).constant(point7));
        pause(300);
        volley();
        follow(curve(point8Start, point8Control1, point8).linear(point8Start, point8), () -> flower(true));
        follow(line(point8, point9).constant(point9));
        pause(1000);
        follow(line(point9, point10).reverseTangent(), () -> flower(false));
        volley();
        intakeOff();
        follow(curve(point10, point11Control1, point11).tangent());
    }
}
