package org.firstinspires.ftc.teamcode.subsystems.shooter;

import java.io.BufferedReader;
import java.io.IOException;
import java.io.Reader;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.DoubleUnaryOperator;

/**
 * Replaces the hand-measured shot table with the flight model, calibrated from a handful of standing shots.
 *
 * Calibrate: stand at 5 distances spanning where you shoot (45..145 in), and at each fire 2 balls at each
 * of 3 hood settings (3 deg in from each end, and the middle): 30 balls. For each ball write how
 * far long (+) or short (-) of the cell's centre it came down through the rim height (0 for a clean centre
 * make) in the ShotLog file's offset column. fit() finds the exit efficiency (and its change with wheel
 * speed), the launch-angle offset, drag and lift that explain those shots; modelTable() then builds the
 * table the solver runs on from the model, so nothing has to be measured row by row.
 */
public final class ShotCalibration {
    /** One standing shot: horizontal distance from the turret axis to the cell centre (in), the wheel
     *  reading (in/s), the hood's launch angle (rad), and where it came down: long + / short - (in). */
    public static final class Shot {
        public final double distance, wheel, launch, offset;

        public Shot(double distance, double wheel, double launch, double offset) {
            this.distance = distance;
            this.wheel = wheel;
            this.launch = launch;
            this.offset = offset;
        }
    }

    /** Prior 1-sigma around the starting values of what is fitted: EXIT_EFFICIENCY, ETA_PER_WHEEL per
     *  100 in/s, LAUNCH_OFFSET_DEG, Cd, Cl max, ETA_PER_DEG x 10, SPIN_RATIO. Keeps a few shots from
     *  wandering off along a trade-off; a sigma near 0 pins that one. Spin is pinned: in SotmSim, fitting
     *  it never beat leaving it (Cl max absorbs the lift). */
    public static double[] PRIOR_SIGMA = {0.15, 0.05, 3, 0.1, 0.1, 0.03, 1e-9};
    /** Shot-to-shot scatter plus reading error of one observed offset (in). */
    public static double SHOT_SIGMA_IN = 2;

    public final List<Shot> shots = new ArrayList<>();

    public ShotCalibration add(double distance, double wheel, double launch, double offset) {
        shots.add(new Shot(distance, wheel, launch, offset));
        return this;
    }

    /**
     * Levenberg-Marquardt on the shots' offsets, writing the result into BallFlight and the ball.
     * Returns the rms offset the fitted model leaves (in): about the shot scatter when the model fits.
     */
    public double fit(BallFlight.Ball ball, double exitZ, double targetZ) {
        double[] x = get(ball), x0 = x.clone();
        double[] r = residuals(x, x0, ball, exitZ, targetZ);
        double cost = dot(r, r), lambda = 1e-2;
        // A guess too slow to reach the rim leaves every shot on the flat -60 floor, where LM has no slope:
        // start from (and centre the prior on) the exit efficiency that explains the shots best.
        for (double e = 0.2; e <= 1.5; e += 0.02) {
            double[] xs = x.clone(), xs0 = x0.clone();
            xs[0] = xs0[0] = e;
            double[] rs = residuals(xs, xs0, ball, exitZ, targetZ);
            double cs = dot(rs, rs);
            if (cs < cost) { x = xs; x0 = xs0; r = rs; cost = cs; }
        }
        int m = x.length;
        for (int it = 0; it < 40 && lambda < 1e7; it++) {
            double[][] jt = new double[m][];
            for (int j = 0; j < m; j++) {
                double h = 1e-3 * PRIOR_SIGMA[j];
                double[] xp = x.clone();
                xp[j] += h;
                double[] rp = residuals(xp, x0, ball, exitZ, targetZ);
                jt[j] = new double[r.length];
                for (int i = 0; i < r.length; i++) jt[j][i] = (rp[i] - r[i]) / h;
            }
            double[][] a = new double[m][m + 1];
            for (int j = 0; j < m; j++) {
                for (int k = 0; k < m; k++) a[j][k] = dot(jt[j], jt[k]);
                a[j][j] *= 1 + lambda;
                a[j][m] = -dot(jt[j], r);
            }
            double[] dx = solve(a);
            double[] xn = x.clone();
            for (int j = 0; j < m; j++) xn[j] += dx[j];
            double[] rn = residuals(xn, x0, ball, exitZ, targetZ);
            double cn = dot(rn, rn);
            if (cn < cost) {
                boolean done = cost - cn < 1e-6 * cost;
                x = xn;
                r = rn;
                cost = cn;
                lambda /= 3;
                if (done) break;
            } else {
                lambda *= 4;
            }
        }
        set(x, ball);
        double ss = 0;
        for (int i = 0; i < shots.size(); i++) ss += r[i] * r[i];
        return SHOT_SIGMA_IN * Math.sqrt(ss / Math.max(1, shots.size()));
    }

    private double[] residuals(double[] x, double[] x0, BallFlight.Ball ball, double exitZ, double targetZ) {
        set(x, ball);
        double[] r = new double[shots.size() + x.length];
        for (int i = 0; i < shots.size(); i++) {
            Shot s = shots.get(i);
            double c = carry(s.launch, s.wheel, ball, exitZ, targetZ);
            double miss = Double.isNaN(c) ? -60 : c - (s.distance - ShotSolver.EXIT_RADIUS); // never got up there: very short
            r[i] = (miss - s.offset) / SHOT_SIGMA_IN;
        }
        for (int j = 0; j < x.length; j++) r[shots.size() + j] = (x[j] - x0[j]) / PRIOR_SIGMA[j];
        return r;
    }

    private static double[] get(BallFlight.Ball b) {
        return new double[]{BallFlight.EXIT_EFFICIENCY, BallFlight.ETA_PER_WHEEL * 100, BallFlight.LAUNCH_OFFSET_DEG, b.cd, b.clMax,
                BallFlight.ETA_PER_DEG * 10, BallFlight.SPIN_RATIO};
    }

    private static void set(double[] x, BallFlight.Ball b) {
        BallFlight.EXIT_EFFICIENCY = x[0];
        BallFlight.ETA_PER_WHEEL = x[1] / 100;
        BallFlight.LAUNCH_OFFSET_DEG = x[2];
        b.cd = Math.max(0.05, x[3]);
        b.clMax = Math.max(0, x[4]);
        BallFlight.ETA_PER_DEG = x[5] / 10;
        BallFlight.SPIN_RATIO = x[6]; // signed: topspin (undershooter) is negative
    }

    private static double dot(double[] a, double[] b) {
        double s = 0;
        for (int i = 0; i < a.length; i++) s += a[i] * b[i];
        return s;
    }

    /** Gaussian elimination with partial pivoting on an augmented m x (m+1) matrix. */
    private static double[] solve(double[][] a) {
        int m = a.length;
        for (int c = 0; c < m; c++) {
            int p = c;
            for (int i = c + 1; i < m; i++) if (Math.abs(a[i][c]) > Math.abs(a[p][c])) p = i;
            double[] t = a[c]; a[c] = a[p]; a[p] = t;
            if (Math.abs(a[c][c]) < 1e-12) continue;
            for (int i = c + 1; i < m; i++) {
                double f = a[i][c] / a[c][c];
                for (int k = c; k <= m; k++) a[i][k] -= f * a[c][k];
            }
        }
        double[] x = new double[m];
        for (int i = m - 1; i >= 0; i--) {
            double s = a[i][m];
            for (int k = i + 1; k < m; k++) s -= a[i][k] * x[k];
            x[i] = Math.abs(a[i][i]) < 1e-12 ? 0 : s / a[i][i];
        }
        return x;
    }

    // ---------------------------------------------------------------- the table, from the model

    /** Horizontal carry of a standing shot to a height (descending); NaN if it never gets up there. */
    public interface Carry { double at(double pitch, double wheel); }

    private static final double[] S = new double[BallFlight.N], OUT = new double[3];

    static double carry(double pitch, double wheel, BallFlight.Ball b, double exitZ, double targetZ) {
        BallFlight.launch(S, 0, 0, exitZ, 0, pitch, wheel, 0, 0, b);
        return BallFlight.crossDescending(S, targetZ, b, OUT) ? OUT[0] : Double.NaN;
    }

    /** The table the solver needs, from the calibrated model: what measuring every row standing still would give. */
    public static ShotTable2 modelTable(BallFlight.Ball b, double exitZ, double targetZ, double designPitch, double exitRadius) {
        return buildTable((p, w) -> carry(p, w, b, exitZ, targetZ), designPitch, d -> d - exitRadius);
    }

    /** Distances the table covers (in, from the turret axis): past the far launch zone. */
    public static double TABLE_MIN = 30, TABLE_MAX = 160, TABLE_STEP = 5;


    /** Per distance: the design-angle speed, and the hit angle at speeds 20 in/s apart around it.
     *  flightFor: the carry a row's distance needs (the distance less the exit radius). */
    public static ShotTable2 buildTable(Carry carry, double designPitch, DoubleUnaryOperator flightFor) {
        ShotTable2 t = new ShotTable2().clear();
        for (double d = TABLE_MIN; d <= TABLE_MAX; d += TABLE_STEP) {
            double flight = flightFor.applyAsDouble(d);
            double pitch = designPitch, wt = speedFor(carry, pitch, flight);
            if (Double.isNaN(wt)) continue;
            double[] row = new double[18];
            int n = 0;
            for (int k = -4; k <= 4; k++) {
                double wi = wt + 20 * k, p = hitPitch(carry, wi, flight, pitch);
                if (Double.isNaN(p)) continue;
                row[n++] = wi;
                row[n++] = p;
            }
            t.put(d, wt, Arrays.copyOf(row, n));
        }
        return t;
    }

    /** Slowest speed whose shot at this pitch carries the flight distance; NaN if none up to 1500 in/s does. */
    static double speedFor(Carry carry, double pitch, double flight) {
        double lo = 100, hi = 100; // too fast lofts past the flight-time cap, so grow up from slow
        while (hi < 1500 && !(carry.at(pitch, hi) > flight)) hi += 50;
        if (!(carry.at(pitch, hi) > flight)) return Double.NaN;
        for (int i = 0; i < 40; i++) {
            double mid = (lo + hi) / 2, c = carry.at(pitch, mid);
            if (Double.isNaN(c) || c < flight) lo = mid; else hi = mid;
        }
        return (lo + hi) / 2;
    }

    /** Launch angle nearest seed (the steep branch, within 20 deg) that carries the flight distance at this speed. */
    static double hitPitch(Carry carry, double wheel, double flight, double seed) {
        double step = Math.toRadians(1);
        for (int k = 0; k < 20; k++) {
            for (int sgn = -1; sgn <= 1; sgn += 2) {
                double a = seed + sgn * k * step, c = a + sgn * step;
                double fa = carry.at(a, wheel) - flight, fc = carry.at(c, wheel) - flight;
                if (Double.isNaN(fa) || Double.isNaN(fc) || (fa > 0) == (fc > 0)) continue;
                for (int i = 0; i < 40; i++) {
                    double mid = (a + c) / 2, fm = carry.at(mid, wheel) - flight;
                    if (Double.isNaN(fm)) return Double.NaN;
                    if ((fm > 0) == (fa > 0)) { a = mid; fa = fm; } else c = mid;
                }
                return (a + c) / 2;
            }
        }
        return Double.NaN;
    }

    // ---------------------------------------------------------------- real shots

    /** Reads a ShotLog CSV: rows with an offset filled in become shots (launchDeg in degrees). */
    public static ShotCalibration fromCsv(Reader in) throws IOException {
        BufferedReader r = new BufferedReader(in);
        List<String> head = Arrays.asList(r.readLine().trim().split("\\s*,\\s*"));
        int di = head.indexOf("distance"), wi = head.indexOf("wheel"), li = head.indexOf("launchDeg"), oi = head.indexOf("offset");
        if (di < 0 || wi < 0 || li < 0 || oi < 0) throw new IOException("need distance, wheel, launchDeg and offset columns, got " + head);
        ShotCalibration c = new ShotCalibration();
        for (String line; (line = r.readLine()) != null; ) {
            String[] f = line.split("\\s*,\\s*", -1);
            if (f.length <= Math.max(Math.max(di, wi), Math.max(li, oi)) || f[oi].trim().isEmpty()) continue;
            c.add(Double.parseDouble(f[di].trim()), Double.parseDouble(f[wi].trim()),
                    Math.toRadians(Double.parseDouble(f[li].trim())), Double.parseDouble(f[oi].trim()));
        }
        return c;
    }
}
