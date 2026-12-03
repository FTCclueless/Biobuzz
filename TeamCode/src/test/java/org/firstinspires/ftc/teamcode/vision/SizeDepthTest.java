package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertSame;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.utils.Vector2;
import org.junit.Test;

import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/** Ball size as a second depth cue (GroundProjection.rangeFromSize / fuseSizeRange, BallDetection.angularDiameter). */
public class SizeDepthTest {
    static final double R = BallDetection.POLLEN_RADIUS;

    static double fx() { return BallDetection.LL_IMAGE_W / 2 / Math.tan(Math.toRadians(BallDetection.LL_HFOV_DEG) / 2); }
    static double fy() { return BallDetection.LL_IMAGE_H / 2 / Math.tan(Math.toRadians(BallDetection.LL_VFOV_DEG) / 2); }

    /** Square box of angular diameter a centred at pixel (u, v). */
    static List<List<Double>> box(double u, double v, double a) {
        double cx = BallDetection.LL_IMAGE_W / 2, cy = BallDetection.LL_IMAGE_H / 2;
        double au = Math.atan((u - cx) / fx()), av = Math.atan((v - cy) / fy());
        double x0 = cx + fx() * Math.tan(au - a / 2), x1 = cx + fx() * Math.tan(au + a / 2);
        double y0 = cy + fy() * Math.tan(av - a / 2), y1 = cy + fy() * Math.tan(av + a / 2);
        return Arrays.asList(Arrays.asList(x0, y0), Arrays.asList(x1, y0), Arrays.asList(x1, y1), Arrays.asList(x0, y1));
    }

    @Test
    public void sizeGivesBackTheRange() {
        double h = BallDetection.CAM_HEIGHT;
        for (double d : new double[]{15, 30, 60, 90}) {
            double a = 2 * Math.asin(R / Math.hypot(d, h - R));
            assertEquals(d, GroundProjection.rangeFromSize(a, h, R), 1e-9);
        }
        assertTrue("a ball that big would be inside the lens", Double.isNaN(GroundProjection.rangeFromSize(1.0, h, R)));
    }

    @Test
    public void boxCornersGiveTheAngularDiameter() {
        double a = Math.toRadians(4);
        assertEquals(a, BallDetection.angularDiameter(box(320, 300, a)), 1e-9);
        assertEquals(a, BallDetection.angularDiameter(box(150, 400, a)), 2e-3 * a); // off-axis: tiny ellipse error
        assertTrue("clipped by the image edge", Double.isNaN(BallDetection.angularDiameter(box(5, 300, a))));
        List<List<Double>> two = box(320, 300, a); // two touching balls merged into one wide box
        two.set(1, Arrays.asList(two.get(1).get(0) + 40, two.get(1).get(1)));
        two.set(2, Arrays.asList(two.get(2).get(0) + 40, two.get(2).get(1)));
        assertTrue("not ball-shaped", Double.isNaN(BallDetection.angularDiameter(two)));
    }

    @Test
    public void disagreeingCuesFallBackToTheFloor() {
        Vector2 ground = new Vector2(48, 0);
        assertSame(ground, GroundProjection.fuseSizeRange(ground, 8.9, 0, 13.78, R, 15, Math.toRadians(0.75), 2 / fx()));
        assertSame(ground, GroundProjection.fuseSizeRange(ground, 8.9, 0, 13.78, R, Double.NaN, Math.toRadians(0.75), 2 / fx()));
        Vector2 f = GroundProjection.fuseSizeRange(ground, 8.9, 0, 13.78, R, 40, Math.toRadians(0.75), 2 / fx());
        assertEquals(0, f.y, 1e-9); // stays on the bearing
        assertTrue("between the floor (39.1 from the lens) and size (40) ranges", f.x > 48 && f.x < 8.9 + 40);
    }

    @Test
    public void fusionBeatsTheFloorAloneUnderRealisticErrors() {
        double h = BallDetection.CAM_HEIGHT, p = BallDetection.CAM_PITCH_DOWN, f = BallDetection.CAM_FORWARD;
        double sPitch = Math.toRadians(BallDetection.PITCH_SIGMA_DEG), sBox = BallDetection.BOX_SIGMA_PX / fx();
        Random rnd = new Random(7);
        System.out.printf(Locale.US, "Depth RMS error, mount h %.2f in, pitch %.0f deg; per run: pitch bias ~%.2f deg, per frame: ty 0.3 deg, box %.0f px%n",
                h, p, BallDetection.PITCH_SIGMA_DEG, BallDetection.BOX_SIGMA_PX);
        System.out.println("  dist    floor only   fused   (size used)");
        for (double d : new double[]{24, 36, 48, 60, 72}) {
            double eg = 0, ef = 0;
            int used = 0, n = 4000;
            for (int i = 0; i < n; i++) {
                double bias = rnd.nextGaussian() * BallDetection.PITCH_SIGMA_DEG; // the mount's believed pitch is off by this
                double tyTrue = p - Math.toDegrees(Math.atan2(h - R, d - f));
                double ty = tyTrue + rnd.nextGaussian() * 0.3;
                Vector2 g = GroundProjection.toRobotFrame(0, ty, f, 0, h, p + bias, 0, R, 1e9);
                double a = 2 * Math.asin(R / Math.hypot(d - f, h - R)) + rnd.nextGaussian() * sBox;
                Vector2 fu = GroundProjection.fuseSizeRange(g, f, 0, h, R, GroundProjection.rangeFromSize(a, h, R), sPitch, sBox);
                eg += (g.x - d) * (g.x - d);
                ef += (fu.x - d) * (fu.x - d);
                if (fu != g) used++;
            }
            eg = Math.sqrt(eg / n); ef = Math.sqrt(ef / n);
            System.out.printf(Locale.US, "  %3.0f in   %5.2f in    %5.2f in   %3.0f%%%n", d, eg, ef, 100.0 * used / n);
            assertTrue("fusion never worse at " + d + " in", ef <= eg * 1.02);
        }
    }
}
