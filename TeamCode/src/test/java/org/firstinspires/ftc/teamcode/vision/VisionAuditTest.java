package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.utils.Vector2;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * What the vision can and can't do on the field, from geometry alone (no camera needed).
 *
 * Hive tag positions are ESTIMATES from Manual Fig 9-9 / 9-10 (+/- 3 in): with the hive tipped 30 deg, the
 * sticker on the bottom face of the up cell sits ~50.5 in above the tiles, the down cell's ~35.1 in, both
 * facing down and tilted 30 deg toward the up cell's side. Measure a real field before trusting the margins.
 */
public class VisionAuditTest {
    static final double PIVOT_Z = 43.95, ARM = (18.84 + 12.04) / 2, BELOW_ARM = 1.3, TIP = Math.toRadians(30);
    static final double HIVE_Y = -25.5 / 2; // red
    /** Arducam assumptions: 640x480, ~70 deg HFOV (fx ~457 px). Change if yours differs. */
    static final double FX = 457, W = 640, H = 480;
    /** Red shot spots the planned autos use (x, y, heading deg); blue is the same rotated. */
    static final double[][] SHOTS = {{-3, -57, -60}, {3, -57, -60}, {3, -57, 45}, {-15, -51, 75},
            {15, -51, -45}, {-18, -48, -75}, {-18, -48, 75}, {18, -48, -30}};

    /** Tag sticker centre {x, y, z} and its normal {nx, nz} for the cell on cellSide, with upSide up. */
    static double[] tag(int cellSide, int upSide) {
        double a = upSide * TIP; // rigid hive rotation about the y axis, up cell's end goes up
        double fx = cellSide * ARM, fz = -BELOW_ARM;
        double x = fx * Math.cos(a) - fz * Math.sin(a), z = fx * Math.sin(a) + fz * Math.cos(a);
        // normal (0, -1) rotated the same way
        return new double[]{x, HIVE_Y, PIVOT_Z + z, Math.sin(a), -Math.cos(a)};
    }

    @Test
    public void tagHeightsSitEitherSideOfThePivotSplit() {
        for (int up : new int[]{1, -1}) {
            double zUp = tag(up, up)[2], zDown = tag(-up, up)[2];
            System.out.printf(Locale.US, "hive %+d up: up-cell tag z %.1f, down-cell tag z %.1f, split %.2f (margins %.1f / %.1f in)%n",
                    up, zUp, zDown, HiveTracker.SPLIT_Z_IN, zUp - HiveTracker.SPLIT_Z_IN, HiveTracker.SPLIT_Z_IN - zDown);
            assertTrue(zUp > HiveTracker.SPLIT_Z_IN + 4 && zDown < HiveTracker.SPLIT_Z_IN - 4);
        }
    }

    /** z the camera would report: range scaled by s (bad intrinsics), elevation off by dPitch (bad mount). */
    static double measuredZ(double[] cam, double[] t, double s, double dPitchDeg) {
        double dx = t[0] - cam[0], dy = t[1] - cam[1], dz = t[2] - cam[2];
        double r = Math.sqrt(dx * dx + dy * dy + dz * dz), el = Math.atan2(dz, Math.hypot(dx, dy));
        return cam[2] + s * r * Math.sin(el + Math.toRadians(dPitchDeg));
    }

    static ArducamAprilTags.Tag fake(int id, double z) {
        return new ArducamAprilTags.Tag(id, ArducamAprilTags.groupOf(id), null, 0, 0, z, new Vector2(0, 0), 50, 0);
    }

    @Test
    public void hiveTrackerUnderCalibrationError() {
        int[] okOne = new int[2], okBoth = new int[2], wrongOne = new int[2]; // [all, within 10% / 2 deg]
        int[] n = new int[2];
        for (double[] s0 : SHOTS) {
            double[] cam = {s0[0], s0[1], ArducamAprilTags.CAM_HEIGHT};
            for (int up : new int[]{1, -1}) {
                for (double s = 0.8; s <= 1.2001; s += 0.05) {
                    for (double dp = -5; dp <= 5; dp += 1) {
                        int tight = Math.abs(s - 1) <= 0.1001 && Math.abs(dp) <= 2 ? 1 : 0;
                        double zAud = measuredZ(cam, tag(1, up), s, dp), zFar = measuredZ(cam, tag(-1, up), s, dp);
                        // both cells in view
                        HiveTracker both = new HiveTracker(null, true);
                        both.observe(Arrays.asList(fake(34, zAud), fake(30, zFar)), 0);
                        both.observe(Arrays.asList(fake(34, zAud), fake(30, zFar)), 1000);
                        // only the audience cell in view
                        HiveTracker one = new HiveTracker(null, true);
                        one.observe(Arrays.asList(fake(34, zAud)), 0);
                        one.observe(Arrays.asList(fake(34, zAud)), 1000);
                        for (int k = 0; k <= tight; k++) {
                            n[k]++;
                            if (both.upSide() == up) okBoth[k]++;
                            if (one.upSide() == up) okOne[k]++;
                            if (one.upSide() == -up) wrongOne[k]++;
                        }
                    }
                }
            }
        }
        System.out.printf(Locale.US, "HiveTracker right, range scale 0.8..1.2 x pitch err +/-5 deg: both cells %.1f%%, one cell %.1f%%%n",
                100.0 * okBoth[0] / n[0], 100.0 * okOne[0] / n[0]);
        System.out.printf(Locale.US, "                   within 10%% / 2 deg:                   both cells %.1f%%, one cell %.1f%%%n",
                100.0 * okBoth[1] / n[1], 100.0 * okOne[1] / n[1]);
        assertEquals("comparing the two cells never gets it wrong", n[0], okBoth[0]);
        // Near the split, SPLIT_MARGIN_IN abstains (upSide 0, the shooter falls back to the nearest cell): safe, unlike a wrong cell.
        assertEquals("one cell vs the split never picks the wrong cell once calibrated", 0, wrongOne[1]);
    }

    @Test
    public void canTheArducamResolveTheTagsFromTheShotSpots() {
        double vHalf = Math.toDegrees(Math.atan(H / 2 / FX)), hHalf = Math.toDegrees(Math.atan(W / 2 / FX));
        System.out.printf(Locale.US, "Arducam fx %.0f: HFOV %.0f, VFOV %.0f deg, pitch up %.0f, height %.0f in, decimation %.0f%n",
                FX, 2 * hHalf, 2 * vHalf, ArducamAprilTags.CAM_PITCH_UP, ArducamAprilTags.CAM_HEIGHT, ArducamAprilTags.DECIMATION);
        System.out.println("  shot spot          hive  cell   range  off-normal  tag px (narrow, decimated)  elev  in VFOV  bearing vs heading");
        int seen = 0, total = 0;
        for (double[] s : SHOTS) {
            for (int up : new int[]{1, -1}) {
                for (int cell : new int[]{1, -1}) {
                    double[] t = tag(cell, up);
                    double dx = s[0] - t[0], dy = s[1] - t[1], dz = ArducamAprilTags.CAM_HEIGHT - t[2];
                    double r = Math.sqrt(dx * dx + dy * dy + dz * dz);
                    double cosOff = (dx * t[3] + dz * t[4]) / r; // normal has no y part
                    double off = Math.toDegrees(Math.acos(cosOff));
                    double px = FX * 3.25 / r, narrow = px * cosOff, dec = narrow / ArducamAprilTags.DECIMATION;
                    double el = Math.toDegrees(Math.atan2(-dz, Math.hypot(dx, dy)));
                    boolean inV = Math.abs(el - ArducamAprilTags.CAM_PITCH_UP) <= vHalf;
                    double bearing = Math.toDegrees(Math.IEEEremainder(Math.atan2(-dy, -dx) - Math.toRadians(s[2]), 2 * Math.PI));
                    // 36h11 needs ~10 px across the narrow side after decimation to find the quad.
                    boolean ok = cosOff > 0.34 && dec >= 10 && inV;
                    total++;
                    if (ok) seen++;
                    System.out.printf(Locale.US, "  (%4.0f,%4.0f,%4.0f)  %+d   %s   %5.1f   %5.1f deg   %5.1f / %5.1f              %4.0f  %-5s   %+5.0f%s%n",
                            s[0], s[1], s[2], up, cell == up ? "up  " : "down", r, off, px, dec, el, inV, bearing,
                            Math.abs(bearing) > hHalf ? "  (outside HFOV if chassis-mounted facing forward)" : "");
                }
            }
        }
        System.out.printf(Locale.US, "  resolvable (size + angle + vertical FOV, ignoring heading): %d / %d%n", seen, total);
        assertTrue(total > 0);
    }

    /** ty the Limelight would report for a ball straight ahead at dist from the robot centre. */
    static double tyFor(double dist, double h, double pitchDown, double camForward, double r) {
        return pitchDown - Math.toDegrees(Math.atan2(h - r, dist - camForward));
    }

    @Test
    public void limelightRangeErrorFromMountError() {
        double h = BallDetection.CAM_HEIGHT, p = BallDetection.CAM_PITCH_DOWN, f = BallDetection.CAM_FORWARD, r = BallDetection.POLLEN_RADIUS;
        System.out.printf(Locale.US, "Limelight mount h %.1f in, pitch down %.1f deg: range error for a POLLEN straight ahead%n", h, p);
        System.out.println("  dist   1 deg pitch off   0.5 in height off   1 in forward off");
        for (double d : new double[]{18, 30, 42, 54, 66}) {
            double ty = tyFor(d, h, p, f, r);
            Vector2 good = GroundProjection.toRobotFrame(0, ty, f, 0, h, p, 0, r, 1e9);
            Vector2 pe = GroundProjection.toRobotFrame(0, ty, f, 0, h, p + 1, 0, r, 1e9);
            Vector2 he = GroundProjection.toRobotFrame(0, ty, f, 0, h + 0.5, p, 0, r, 1e9);
            Vector2 fe = GroundProjection.toRobotFrame(0, ty, f + 1, 0, h, p, 0, r, 1e9);
            assertNotNull(good);
            assertEquals(d, good.x, 1e-6);
            System.out.printf(Locale.US, "  %4.0f   %+6.1f in         %+6.1f in           %+6.1f in%n", d,
                    pe == null ? Double.NaN : pe.x - d, he.x - d, fe.x - d);
        }
    }

    /** tx, ty that a mount would report for a ball at (bx, by): Newton on the forward projection. */
    static double[] txTyFor(double bx, double by, double f, double l, double h, double pitch, double yaw, double r) {
        // Start from the flat-ground guess so Newton never steps above the horizon.
        double tx = yaw - Math.toDegrees(Math.atan2(by - l, bx - f));
        double ty = pitch - Math.toDegrees(Math.atan2(h - r, Math.hypot(bx - f, by - l)));
        for (int i = 0; i < 50; i++) {
            Vector2 v = GroundProjection.toRobotFrame(tx, ty, f, l, h, pitch, yaw, r, 1e9);
            Vector2 a = GroundProjection.toRobotFrame(tx + 1e-4, ty, f, l, h, pitch, yaw, r, 1e9);
            Vector2 b = GroundProjection.toRobotFrame(tx, ty + 1e-4, f, l, h, pitch, yaw, r, 1e9);
            double ex = v.x - bx, ey = v.y - by;
            double j11 = (a.x - v.x) / 1e-4, j12 = (b.x - v.x) / 1e-4, j21 = (a.y - v.y) / 1e-4, j22 = (b.y - v.y) / 1e-4;
            double det = j11 * j22 - j12 * j21;
            tx -= (j22 * ex - j12 * ey) / det;
            ty -= (-j21 * ex + j11 * ey) / det;
        }
        return new double[]{tx, ty};
    }

    @Test
    public void mountFitRecoversPitchAndYaw() {
        List<double[]> mounts = new ArrayList<>();
        mounts.add(new double[]{8.9, 0, 10, 20, 0});
        mounts.add(new double[]{6, 3, 12, 27, 4});
        mounts.add(new double[]{-5, -2, 9, 15, -7});
        for (double[] m : mounts) {
            for (double dist : new double[]{24, 36, 60}) {
                double[] t = txTyFor(dist, 0, m[0], m[1], m[2], m[3], m[4], 1.4);
                double[] fit = GroundProjection.fitPitchYaw(t[0], t[1], m[0], m[1], m[2], 1.4, dist, 0);
                assertNotNull(fit);
                assertEquals(m[3], fit[0], 1e-3);
                assertEquals(m[4], fit[1], 1e-3);
            }
        }
    }
}
