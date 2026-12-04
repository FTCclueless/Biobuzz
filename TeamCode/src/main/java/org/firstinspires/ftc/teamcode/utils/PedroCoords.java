package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;

public class PedroCoords {
    public static Pose toField(double pedroX, double pedroY, double pedroHeadingDeg) {
        return new Pose(72 - pedroY, pedroX - 72, Math.toRadians(pedroHeadingDeg + 90));
    }

    public static Pose toField(Pose pedro) {
        return new Pose(72 - pedro.y(), pedro.x() - 72, pedro.heading() + Math.PI / 2);
    }

    public static Pose toPedro(double fieldX, double fieldY, double fieldHeadingRad) {
        return new Pose(fieldY + 72, 72 - fieldX, fieldHeadingRad - Math.PI / 2);
    }

    public static Pose toPedro(Pose field) {
        return toPedro(field.x(), field.y(), field.heading());
    }

    public static Pose toPedro(Pose2d field) {
        return toPedro(field.x, field.y, field.heading);
    }

    public static Pose mirror(Pose field) {
        return new Pose(-field.x(), -field.y(), field.heading() + Math.PI);
    }
}
