package org.firstinspires.ftc.teamcode.pedroPathing.localization;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.utils.AngleUtil;

/**
 * Turn the robot TURNS full turns by hand, either way, keeping its centre over one spot: with the pod offsets
 * at 0 the reported position circles, and the circle gives the offsets. Copy them into PodOffsets.
 * Turning about a point off centre adds that distance straight to the offsets.
 */
@Config
@TeleOp(group = "1")
public class OffsetsTuner extends OpMode {
    public static double TURNS = 20;

    private Follower follower;
    private final Fit fit = new Fit();

    @Override
    public void init() {
        Constants.pinpointConfig.xPodOffset.set(0.0);
        Constants.pinpointConfig.yPodOffset.set(0.0);
        follower = Constants.create(hardwareMap);
        follower.setPose(Pose.zero());
        follower.update();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Press START, then turn the robot by hand " + TURNS + " full turns, all one way.");
        telemetry.addLine("Keep its centre over one spot on the floor.");
        telemetry.update();
    }

    @Override
    public void loop() {
        follower.update();
        boolean done = fit.turns() >= TURNS;
        if (!done) fit.add(follower.pose().x(), follower.pose().y(), follower.pose().heading());

        telemetry.addData("turns", "%.2f / %.0f%s", fit.turns(), TURNS, done ? "  DONE" : "");
        if (fit.turns() >= 1) {
            telemetry.addLine("Put these in PodOffsets (inches):");
            telemetry.addData("X_POD_OFFSET", "%.4f", fit.xPodOffset());
            telemetry.addData("Y_POD_OFFSET", "%.4f", fit.yPodOffset());
        }
        telemetry.update();
    }

    /**
     * Least squares of position = centre + (yPod + i xPod) e^(i heading). The free centre takes up where the
     * turn started and most of the robot's wandering.
     */
    static final class Fit {
        /** Sampled by angle, not time, so pausing doesn't weight one heading. */
        private static final double STEP = Math.toRadians(5);

        private double lastHeading = Double.NaN, turned = 0, sampledAt = Double.NaN;
        private double n, sx, sy, sc, ss, sRe, sIm;

        void add(double x, double y, double heading) {
            if (!Double.isNaN(lastHeading)) turned += AngleUtil.clipAngle(heading - lastHeading);
            lastHeading = heading;
            if (Math.abs(turned - sampledAt) < STEP) return;
            sampledAt = turned;
            double c = Math.cos(heading), s = Math.sin(heading);
            n++;
            sx += x;
            sy += y;
            sc += c;
            ss += s;
            sRe += x * c + y * s;
            sIm += y * c - x * s;
        }

        double turns() { return Math.abs(turned) / (2 * Math.PI); }

        /** X (forward) pod, inches left of centre. */
        double xPodOffset() { return (sIm / n - (sy * sc - sx * ss) / (n * n)) / spread(); }

        /** Y (strafe) pod, inches forward of centre. */
        double yPodOffset() { return (sRe / n - (sx * sc + sy * ss) / (n * n)) / spread(); }

        private double spread() { return 1 - (sc * sc + ss * ss) / (n * n); }
    }
}
