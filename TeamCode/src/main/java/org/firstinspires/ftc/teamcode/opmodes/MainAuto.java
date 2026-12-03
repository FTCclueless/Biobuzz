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
    protected Pose start() {
        return p(65.01, -18.28, -90);
    }

    @Override
    protected void route() {
        Pose start = start();
        Pose path1 = p(65.14, -62.23, -90);
        Pose point2 = p(-48.00, -28.00, -180);
        Pose point2Control1 = p(-47.49, -47.27, 90);
        Pose point3 = p(-57.50, -28.00, -180);
        Pose point4 = p(-46.00, -25.00, -165.96);
        Pose point5Start = p(-46.00, -25.00, -180);
        Pose point5 = p(-53.00, -64.00, 0);
        Pose point6 = p(-24.25, -64.00, 0.01);
        Pose point7 = p(-46.00, -25.00, 0);
        Pose point8Start = p(-46.00, -25.00, 0);
        Pose point8 = p(25.00, -52.00, -90);
        Pose point8Control1 = p(-39.19, -45.77, 90);
        Pose point9 = p(25.00, -58.50, -90);
        Pose point10 = p(53.88, -18.42, -127.54);
        Pose point11 = p(-25.00, -62.81, 178.17);
        Pose point11Control1 = p(34.03, -64.70, 90);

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
