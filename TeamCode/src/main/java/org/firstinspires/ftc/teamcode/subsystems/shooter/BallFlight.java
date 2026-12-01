package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

/**
 * Ball flight after it leaves the shooter, in field inches and seconds (z up from the tiles).
 *
 * Forces, all evaluated against still air:
 *  - gravity, less buoyancy:  g (1 - rho V / m)
 *  - drag:    -1/2 rho Cd A |v| v / m
 *  - Magnus:  +1/2 rho Cl A |v|^2 (w_hat x v_hat) / m, Cl = min(clMax, clPerSpin * S), S = r|w| / |v|
 *  - spin decay: |w| falls as exp(-t / SPIN_DECAY_S) (skin friction torque)
 * The holes don't get their own force term: through-holes act like heavy roughness (higher Cd, a weaker
 * Magnus slope than a smooth ball), and that is what the measured Cd / Cl of the perforated balls capture.
 * Their random wobble (hole orientation at release) is shot-to-shot scatter, not something to aim for.
 *
 * Launch: the ball leaves at EXIT_EFFICIENCY x the wheel's surface speed, with spin SPIN_RATIO x |u| / r
 * (a ball rolling between a wheel and a fixed hood without slip has |S| = 1). Undershooter (wheel above
 * the ball, hood below): the top of the ball is dragged forward, so it leaves with TOPSPIN and Magnus
 * pushes it down: SPIN_RATIO < 0. An overshooter's backspin lifts it: SPIN_RATIO > 0. We run topspin on
 * purpose: a topspinning ball keeps rolling into the hive on contact instead of bouncing back out.
 * plus the robot's velocity at the exit point (translation + omega x r: what "centripetal" turns
 * into for a ball that has left the robot — it just keeps the tangential speed it had).
 */
@Config
public class BallFlight {
    public static class Ball {
        public double diameterIn, massKg, cd, clPerSpin, clMax;

        public Ball(double diameterIn, double massKg, double cd, double clPerSpin, double clMax) {
            this.diameterIn = diameterIn;
            this.massKg = massKg;
            this.cd = cd;
            this.clPerSpin = clPerSpin;
            this.clMax = clMax;
        }
    }

    /** 40-hole outdoor pickleball (Manual 9.8: 2.8 in), mass 24.3 g (middle of the official range).
     *  Free flight, 86 trajectories (Lindsey, TWU 2025): Cd 0.33 (SD 0.08 shot to shot), and BACKSPIN lift
     *  flat near Cl 0.2 whatever the spin (topspin rises with S; Steyn et al. 2024 fit 0.195 S over both).
     *  So backspin Cl saturates at 0.2 from S = 0.4. Topspin (our undershooter) at S 0.8 is ~0.16 on Steyn's
     *  fit: Cl max is what ShotCalibration fits, so the measured shots settle it. */
    public static Ball POLLEN = new Ball(2.8, 0.0243, 0.33, 0.5, 0.20);
    /** 3.6 in perforated ResisDent. Unmeasured: mass scaled from the 5 in ResisDent's 71 g by shell
     *  area, Cd from a wiffle ball (~0.45). Calibrate before trusting NECTAR shots. */
    public static Ball NECTAR = new Ball(3.6, 0.037, 0.45, 0.15, 0.30);

    public static double AIR_DENSITY = 1.2; // kg/m^3
    public static double G = 386.09; // in/s^2
    /** Ball speed / wheel surface speed. The old SOTM code assumed 0.5. Calibrate with calibrateExitEfficiency. */
    public static double EXIT_EFFICIENCY = 0.5;
    /** Change in exit efficiency per in/s of wheel speed away from ETA_REF_WHEEL (fit by ShotCalibration). */
    public static double ETA_PER_WHEEL = 0, ETA_REF_WHEEL = 450;
    /** Change in exit efficiency per degree of hood launch angle away from ETA_REF_DEG: the ball squashes
     *  differently as the hood moves (fit by ShotCalibration). */
    public static double ETA_PER_DEG = 0, ETA_REF_DEG = 60;
    /** The ball's launch angle minus the hood's (deg): hood geometry and ball squash (fit by ShotCalibration). */
    public static double LAUNCH_OFFSET_DEG = 0;
    /** Spin parameter at exit: + backspin (overshooter), - topspin (undershooter: wheel above the ball). */
    public static double SPIN_RATIO = -0.8;
    public static double SPIN_DECAY_S = 3.0;
    public static double DT = 0.012; // s; midpoint steps: < 0.03 in off a 1 ms reference, exact for gravity alone
    public static double MAX_FLIGHT_S = 2.5;

    private static final double M_PER_IN = 0.0254;

    // State layout: x, y, z, vx, vy, vz, wx, wy, wz (in, in/s, rad/s).
    static final int N = 9;

    /** Fills s with the launch state. pitch from horizontal, yaw in the field frame. */
    static void launch(double[] s, double x, double y, double z, double yaw, double pitch,
                       double wheelSpeed, double robotVx, double robotVy, Ball b) {
        double u = (EXIT_EFFICIENCY + ETA_PER_WHEEL * (wheelSpeed - ETA_REF_WHEEL)
                + ETA_PER_DEG * (Math.toDegrees(pitch) - ETA_REF_DEG)) * wheelSpeed;
        pitch += Math.toRadians(LAUNCH_OFFSET_DEG);
        double cp = Math.cos(pitch);
        s[0] = x; s[1] = y; s[2] = z;
        s[3] = u * cp * Math.cos(yaw) + robotVx;
        s[4] = u * cp * Math.sin(yaw) + robotVy;
        s[5] = u * Math.sin(pitch);
        // Positive spin axis points to the shooter's right, so w x v lifts the ball; negative (topspin) sinks it.
        double w = SPIN_RATIO * u / (b.diameterIn / 2);
        s[6] = w * Math.sin(yaw);
        s[7] = -w * Math.cos(yaw);
        s[8] = 0;
    }

    private static void accel(double[] s, Ball b, double[] a) {
        double r = b.diameterIn / 2 * M_PER_IN;
        double area = Math.PI * r * r;
        double vol = 4.0 / 3.0 * Math.PI * r * r * r;
        // 1/2 rho A / m in 1/m, then per inch: accelerations come out in in/s^2 from in/s velocities.
        double k = 0.5 * AIR_DENSITY * area / b.massKg * M_PER_IN;
        double vx = s[3], vy = s[4], vz = s[5];
        double v = Math.sqrt(vx * vx + vy * vy + vz * vz);
        double wx = s[6], wy = s[7], wz = s[8];
        double w = Math.sqrt(wx * wx + wy * wy + wz * wz);

        double ax = -k * b.cd * v * vx, ay = -k * b.cd * v * vy, az = -k * b.cd * v * vz;
        if (w > 1e-9 && v > 1e-9) {
            double spinParam = (b.diameterIn / 2) * w / v;
            double cl = Math.min(b.clMax, b.clPerSpin * spinParam);
            // |v|^2 (w_hat x v_hat) = |v| (w x v) / |w|
            double c = k * cl * v / w;
            ax += c * (wy * vz - wz * vy);
            ay += c * (wz * vx - wx * vz);
            az += c * (wx * vy - wy * vx);
        }
        az -= G * (1 - AIR_DENSITY * vol / b.massKg);
        a[0] = ax; a[1] = ay; a[2] = az;
    }

    private static final double[] A1 = new double[3], A2 = new double[3], MID = new double[N];

    /** One midpoint step. Not thread-safe (shared scratch arrays), like the rest of the robot loop. */
    /** Integration steps taken since start: a cost counter for profiling the solver. */
    public static long steps;

    static void step(double[] s, Ball b, double dt) {
        steps++;
        accel(s, b, A1);
        for (int i = 0; i < 3; i++) {
            MID[i] = s[i] + s[i + 3] * dt / 2;
            MID[i + 3] = s[i + 3] + A1[i] * dt / 2;
            MID[i + 6] = s[i + 6];
        }
        accel(MID, b, A2);
        for (int i = 0; i < 3; i++) {
            s[i] += MID[i + 3] * dt;
            s[i + 3] += A2[i] * dt;
        }
        double decay = Math.exp(-dt / SPIN_DECAY_S);
        s[6] *= decay; s[7] *= decay; s[8] *= decay;
    }

    private static final double[] PREV = new double[N];

    /**
     * Flies the ball until it comes DOWN through height zTarget (how it must enter an upward cell).
     * out = {x, y, t} at the crossing. Returns false if it peaks below zTarget or flies too long.
     * s is consumed.
     */
    static boolean crossDescending(double[] s, double zTarget, Ball b, double[] out) {
        double t = 0;
        while (t < MAX_FLIGHT_S) {
            System.arraycopy(s, 0, PREV, 0, N);
            step(s, b, DT);
            t += DT;
            if (s[5] < 0 && PREV[2] >= zTarget && s[2] < zTarget) {
                double f = (PREV[2] - zTarget) / (PREV[2] - s[2]);
                out[0] = PREV[0] + f * (s[0] - PREV[0]);
                out[1] = PREV[1] + f * (s[1] - PREV[1]);
                out[2] = t - DT + f * DT;
                return true;
            }
            if (s[5] < 0 && s[2] < zTarget) return false; // came down without reaching it
        }
        return false;
    }

    /** Time for the ball to cover a horizontal distance from where it starts; NaN if it lands first. s is consumed. */
    static double timeToHorizontalDistance(double[] s, double dist, Ball b) {
        double x0 = s[0], y0 = s[1], t = 0, prevD = 0;
        while (t < MAX_FLIGHT_S && s[2] > 0) {
            step(s, b, DT);
            t += DT;
            double d = Math.hypot(s[0] - x0, s[1] - y0);
            if (d >= dist) return t - DT + (dist - prevD) / (d - prevD) * DT;
            prevD = d;
        }
        return Double.NaN;
    }

    /**
     * Exit efficiency that makes a stationary shot (wheel speed, launch angle, from exitZ, distance d
     * to a target at zTarget) come down through the target. Returns NaN if no efficiency in 0.2..1.2 does.
     * Shoot a few stationary hits at different distances, run this on each, and average.
     */
    public static double calibrateExitEfficiency(double d, double exitZ, double zTarget,
                                                 double wheelSpeed, double pitch, Ball b) {
        double saved = EXIT_EFFICIENCY;
        try {
            double lo = 0.2, hi = 1.2;
            for (int i = 0; i < 50; i++) {
                double mid = (lo + hi) / 2;
                double e = rangeError(mid, d, exitZ, zTarget, wheelSpeed, pitch, b);
                // NaN = never reached the target height: too slow
                if (Double.isNaN(e) || e < 0) lo = mid; else hi = mid;
            }
            double eta = (lo + hi) / 2;
            return Math.abs(rangeError(eta, d, exitZ, zTarget, wheelSpeed, pitch, b)) < 0.5 ? eta : Double.NaN;
        } finally {
            EXIT_EFFICIENCY = saved;
        }
    }

    private static double rangeError(double eta, double d, double exitZ, double zTarget,
                                     double wheelSpeed, double pitch, Ball b) {
        EXIT_EFFICIENCY = eta;
        double[] s = new double[N], out = new double[3];
        launch(s, 0, 0, exitZ, 0, pitch, wheelSpeed, 0, 0, b);
        return crossDescending(s, zTarget, b, out) ? out[0] - d : Double.NaN;
    }
}
