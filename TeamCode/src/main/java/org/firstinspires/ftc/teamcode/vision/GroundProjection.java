package org.firstinspires.ftc.teamcode.vision;

import org.firstinspires.ftc.teamcode.utils.Vector2;

/**
 * Turns a camera angle measurement (Limelight tx/ty) into a point on the floor.
 *
 * Pure math, no hardware, so it runs in unit tests.
 *
 * Frames:
 *  - Robot frame: +x forward, +y left, +z up, origin at the robot's tracking center on the floor.
 *  - Field frame: same convention as ROBOT_POSITION (inches, radians, CCW positive).
 *
 * The ball's CENTER is what the detector box is centered on, so we intersect the camera ray
 * with the plane z = ballRadius, not z = 0. That matters: with a 10 in camera, a 1.8 in NECTAR
 * radius is an 18% height error if ignored.
 */
public final class GroundProjection {
    private GroundProjection() {}

    /**
     * @param txDeg        horizontal angle to target, degrees, positive = target to the RIGHT (Limelight convention)
     * @param tyDeg        vertical angle to target, degrees, positive = target ABOVE the crosshair
     * @param camForward   camera lens position forward of robot center (in)
     * @param camLeft      camera lens position left of robot center (in)
     * @param camHeight    camera lens height above the floor (in)
     * @param camPitchDown camera tilt toward the floor, degrees (positive = looking down)
     * @param camYaw       camera yaw relative to robot forward, degrees, CCW positive
     * @param targetHeight height of the point being looked at (ball radius) (in)
     * @param maxRange     reject anything farther than this from the camera (in); rays near the
     *                     horizon blow up, so this cuts off the garbage
     * @return the point in the ROBOT frame, or null if the ray never hits the plane / is too far
     */
    public static Vector2 toRobotFrame(double txDeg, double tyDeg,
                                       double camForward, double camLeft, double camHeight,
                                       double camPitchDown, double camYaw,
                                       double targetHeight, double maxRange) {
        double pitch = Math.toRadians(camPitchDown);
        double tanX = Math.tan(Math.toRadians(txDeg));
        double tanY = Math.tan(Math.toRadians(tyDeg));

        // Ray in camera-aligned axes before tilt: forward 1, left -tanX, up tanY.
        // Tilt it down by `pitch` about the camera's left axis.
        double fwd = Math.cos(pitch) + tanY * Math.sin(pitch);
        double up = -Math.sin(pitch) + tanY * Math.cos(pitch);
        double left = -tanX;

        double drop = camHeight - targetHeight;
        if (drop <= 0 || up >= -1e-6) return null; // ray points at or above the target plane

        double t = drop / -up;
        double dx = fwd * t, dy = left * t;
        if (Math.hypot(dx, dy) > maxRange) return null;

        // Yaw the camera-relative offset into the robot frame, then add the mount offset.
        double yaw = Math.toRadians(camYaw);
        double c = Math.cos(yaw), s = Math.sin(yaw);
        return new Vector2(camForward + dx * c - dy * s, camLeft + dx * s + dy * c);
    }

    /**
     * Second depth cue: a ball of radius r whose image is angularDiameter (rad) across has its centre r / sin(a/2)
     * from the lens. Returns the HORIZONTAL range from the lens, or NaN if the size is impossible for this mount.
     */
    public static double rangeFromSize(double angularDiameter, double camHeight, double r) {
        if (!(angularDiameter > 0 && angularDiameter < Math.PI)) return Double.NaN;
        double d3 = r / Math.sin(angularDiameter / 2), dh = camHeight - r;
        return d3 > dh ? Math.sqrt(d3 * d3 - dh * dh) : Double.NaN;
    }

    /**
     * Blends the ground-plane point with the size range, weighting each by its variance, along the same bearing
     * from the lens (the bearing comes from tx and is good either way). Ground range error grows as
     * (d^2 + dh^2) / dh per radian of pitch error; size range error as D^2 / (2r) per radian of box-width error.
     * Returns ground unchanged when sizeRange is NaN or the two disagree by more than 3 sigma: a ball off the
     * floor, partly hidden or merged with a neighbour fools the size cue, the floor cue is the safer one.
     */
    public static Vector2 fuseSizeRange(Vector2 ground, double camForward, double camLeft, double camHeight, double r,
                                        double sizeRange, double sigmaPitchRad, double sigmaDiameterRad) {
        if (ground == null || Double.isNaN(sizeRange)) return ground;
        double gx = ground.x - camForward, gy = ground.y - camLeft, dg = Math.hypot(gx, gy), dh = camHeight - r;
        if (dg < 1e-6) return ground;
        double sg = (dg * dg + dh * dh) / dh * sigmaPitchRad;
        double d3 = Math.hypot(sizeRange, dh);
        double ss = d3 * d3 / (2 * r) * sigmaDiameterRad * d3 / Math.max(sizeRange, 1e-6);
        if (Math.abs(sizeRange - dg) > 3 * Math.hypot(sg, ss)) return ground;
        double wg = 1 / (sg * sg), ws = 1 / (ss * ss), d = (wg * dg + ws * sizeRange) / (wg + ws);
        return new Vector2(camForward + gx / dg * d, camLeft + gy / dg * d);
    }

    /**
     * Mount calibration: the {pitchDown, yaw} (deg) that make a detection at (tx, ty) project onto a ball at
     * (aheadX, leftY) in the robot frame. Newton on toRobotFrame itself, so it inverts exactly what the robot uses.
     * Returns null if it doesn't converge (ball above the camera, or tx/ty garbage).
     */
    public static double[] fitPitchYaw(double txDeg, double tyDeg, double camForward, double camLeft, double camHeight,
                                       double targetHeight, double aheadX, double leftY) {
        double dx = aheadX - camForward, dy = leftY - camLeft;
        double p = Math.toDegrees(Math.atan2(camHeight - targetHeight, Math.hypot(dx, dy))) + tyDeg;
        double y = Math.toDegrees(Math.atan2(dy, dx)) + txDeg;
        for (int i = 0; i < 30; i++) {
            Vector2 f = toRobotFrame(txDeg, tyDeg, camForward, camLeft, camHeight, p, y, targetHeight, 1e9);
            if (f == null) return null;
            double ex = f.x - aheadX, ey = f.y - leftY;
            if (Math.hypot(ex, ey) < 1e-6) return new double[]{p, y};
            double h = 1e-4;
            Vector2 fp = toRobotFrame(txDeg, tyDeg, camForward, camLeft, camHeight, p + h, y, targetHeight, 1e9);
            Vector2 fy = toRobotFrame(txDeg, tyDeg, camForward, camLeft, camHeight, p, y + h, targetHeight, 1e9);
            if (fp == null || fy == null) return null;
            double a = (fp.x - f.x) / h, b = (fy.x - f.x) / h, c = (fp.y - f.y) / h, d = (fy.y - f.y) / h;
            double det = a * d - b * c;
            if (Math.abs(det) < 1e-12) return null;
            p -= (d * ex - b * ey) / det;
            y -= (-c * ex + a * ey) / det;
        }
        return null;
    }

    /** Robot-frame point -> field-frame point, given the robot pose. */
    public static Vector2 robotToField(Vector2 robotPoint, double robotX, double robotY, double robotHeading) {
        double c = Math.cos(robotHeading), s = Math.sin(robotHeading);
        return new Vector2(robotX + robotPoint.x * c - robotPoint.y * s,
                robotY + robotPoint.x * s + robotPoint.y * c);
    }
}
