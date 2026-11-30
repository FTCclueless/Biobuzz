package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.Vector3;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Arrays;
import java.util.Locale;
import java.util.Random;

/**
 * Shoots in a "true" world whose ball and shooter differ from the solver's nominal model (more drag,
 * less lift, a different exit efficiency), with a stationary table measured in that true world, the
 * way the real table is measured on the real robot. Misses are where the ball comes down through the
 * cell's height, compared with the cell opening (~20 x 14 in). The ball leaves when the solver says
 * it will: the turret's travel to the answer plus AIM_LEAD_S.
 */
public class ShotSolverTest {
    static final Vector3 TARGET = new Vector3(13.37, -12.75, 59.55);
    static final BallFlight.Ball NOMINAL = new BallFlight.Ball(2.8, 0.0243, 0.30, 0.195, 0.35);
    static final BallFlight.Ball TRUE_BALL = new BallFlight.Ball(2.8, 0.0243, 0.39, 0.14, 0.35);
    static final double NOMINAL_ETA = 0.50, TRUE_ETA = 0.53;
    static final Pose2d STILL = new Pose2d(0, 0, 0);

    double[] saved;

    @Before
    public void setUp() {
        saved = new double[]{ShotSolver.EXIT_HEIGHT, ShotSolver.TURRET_OFFSET_X, ShotSolver.TURRET_OFFSET_Y,
                ShotSolver.AIM_LEAD_S, ShotSolver.TRACK_ALPHA, BallFlight.EXIT_EFFICIENCY,
                ShotSolver.PHYSICS_USE_TABLE ? 1 : 0, ShotSolver.PREFERRED_LAUNCH_DEG, Shooter.hoodSweep,
                ShotSolver.TURRET_RATE, ShotSolver.ODOMETRY_LATENCY_S, ShotSolver.WHEEL_TAU_S,
                ShotSolver.MAX_EXPECTED_MISS, ShotSolver.TRACK_BETA, ShotSolver.FIRE_LEAD_S, ShotSolver.WHEEL_FILTER,
                ShotSolver.LOOP_WRITE_FRAC};
        ShotSolver.EXIT_HEIGHT = 16;
        ShotSolver.TURRET_OFFSET_X = -4;
        ShotSolver.TURRET_OFFSET_Y = 0;
        ShotSolver.AIM_LEAD_S = 0.1;
        ShotSolver.ODOMETRY_LATENCY_S = 0;
        ShotSolver.LOOP_WRITE_FRAC = 0;
        ShotSolver.TRACK_ALPHA = 1; // each trial is one fresh reading
        ShotSolver.TRACK_BETA = 0;
        // Open-loop checks of the aim itself: the wheel holds its speed, and the confidence gate is off
        // (SotmClosedLoopTest covers both).
        ShotSolver.WHEEL_TAU_S = 1e9;
        ShotSolver.MAX_EXPECTED_MISS = 1e9;
        ShotSolver.FIRE_LEAD_S = 1e9;
        ShotSolver.WHEEL_FILTER = 1;
        // A hood centred on the table's design angle, with the real hood's 16.7 deg of travel.
        Shooter.hoodSweep = Math.toRadians(TABLE_LAUNCH_DEG) - Shooter.HOOD_MAX / Shooter.hoodGearRatio / 2;
    }

    @After
    public void tearDown() {
        ShotSolver.EXIT_HEIGHT = saved[0];
        ShotSolver.TURRET_OFFSET_X = saved[1];
        ShotSolver.TURRET_OFFSET_Y = saved[2];
        ShotSolver.AIM_LEAD_S = saved[3];
        ShotSolver.TRACK_ALPHA = saved[4];
        BallFlight.EXIT_EFFICIENCY = saved[5];
        ShotSolver.PHYSICS_USE_TABLE = saved[6] == 1;
        ShotSolver.PREFERRED_LAUNCH_DEG = saved[7];
        Shooter.hoodSweep = saved[8];
        ShotSolver.TURRET_RATE = saved[9];
        ShotSolver.ODOMETRY_LATENCY_S = saved[10];
        ShotSolver.WHEEL_TAU_S = saved[11];
        ShotSolver.MAX_EXPECTED_MISS = saved[12];
        ShotSolver.TRACK_BETA = saved[13];
        ShotSolver.FIRE_LEAD_S = saved[14];
        ShotSolver.WHEEL_FILTER = saved[15];
        ShotSolver.LOOP_WRITE_FRAC = saved[16];
    }

    /** Launch angle the true robot's table is tuned around: steep, so the ball comes down into the cell. */
    static final double TABLE_LAUNCH_DEG = 70;

    /** The table a team would measure on the true robot: wheel target at the design angle, and the hit angle at nearby speeds. */
    static ShotTable2 measuredTable() {
        BallFlight.EXIT_EFFICIENCY = TRUE_ETA;
        ShotSolver.PHYSICS_USE_TABLE = false;
        ShotSolver.PREFERRED_LAUNCH_DEG = TABLE_LAUNCH_DEG;
        ShotTable2 seed = new ShotTable2().clear().put(80, 450, 450, Math.toRadians(TABLE_LAUNCH_DEG));
        ShotTable2 t = new ShotTable2().clear();
        for (double d = 40; d <= 150; d += 5) {
            Pose2d pose = new Pose2d(TARGET.x - d - ShotSolver.TURRET_OFFSET_X, TARGET.y, 0); // turret straight at it
            double w = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, STILL, 0.02, 450, 0, Double.NaN, TARGET, seed, TRUE_BALL).wheelTarget;
            // Keep the speeds that reach from here; the row needs the target speed itself.
            double[] row = new double[10];
            int n = 0;
            boolean centre = false;
            for (int i = 0; i < 5; i++) {
                double wi = w + (i - 2) * 30;
                ShotSolver.Shot s = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, STILL, 0.02, wi, 0, Double.NaN, TARGET, seed, TRUE_BALL);
                if (!s.method.startsWith("physics")) continue;
                if (i == 2) centre = Math.abs(Math.toDegrees(s.launchAngle) - TABLE_LAUNCH_DEG) < 1; // w is the design-angle speed
                row[n++] = wi;
                row[n++] = s.launchAngle;
            }
            if (centre) t.put(d, w, Arrays.copyOf(row, n));
        }
        BallFlight.EXIT_EFFICIENCY = NOMINAL_ETA;
        return t;
    }

    /** Fires in the true world t seconds from now. The robot holds v and omega; the turret holds its angle relative to the robot. */
    static double miss(double turretAngle, double pitch, double wheel, Pose2d pose, Pose2d v, double t) {
        double eta = BallFlight.EXIT_EFFICIENCY;
        BallFlight.EXIT_EFFICIENCY = TRUE_ETA;
        try {
            double h = pose.heading + v.heading * t;
            double c = Math.cos(h), s = Math.sin(h);
            double ox = ShotSolver.TURRET_OFFSET_X * c - ShotSolver.TURRET_OFFSET_Y * s;
            double oy = ShotSolver.TURRET_OFFSET_X * s + ShotSolver.TURRET_OFFSET_Y * c;
            double[] st = new double[BallFlight.N], out = new double[3];
            double yaw = h - turretAngle; // Turret: angle = heading - field bearing
            BallFlight.launch(st, pose.x + v.x * t + ox, pose.y + v.y * t + oy, ShotSolver.EXIT_HEIGHT, yaw, pitch, wheel,
                    v.x - v.heading * oy, v.y + v.heading * ox, TRUE_BALL);
            if (!BallFlight.crossDescending(st, TARGET.z, TRUE_BALL, out)) return 99;
            return Math.hypot(out[0] - TARGET.x, out[1] - TARGET.y);
        } finally {
            BallFlight.EXIT_EFFICIENCY = eta;
        }
    }

    static double miss(ShotSolver.Shot s, double wheel, Pose2d pose, Pose2d v) {
        return miss(s.turretAngle, s.launchAngle, wheel, pose, v, s.releaseIn);
    }

    static final String[] NAMES = {"no SOTM", "virtual goal", "physics"};

    /**
     * {mean, p95 miss (in), share of trials held} for each method, over the shots it actually takes
     * (a shot that isn't ready is held, as the Shooter does). Like the robot: one solver per method fed
     * a reading every loop, the turret tracking its last answer, the wheel settled 10 in/s off its target.
     */
    static double[][] run(ShotTable2 table, Pose2d pose, Pose2d v, double noise, int trials) {
        Random rng = new Random(7);
        double[][] misses = new double[3][trials];
        int[] held = new int[3];
        double d = Math.hypot(TARGET.x - pose.x, TARGET.y - pose.y);
        double bearing = Math.atan2(TARGET.y - pose.y, TARGET.x - pose.x);
        double tracking = Turret.fromFieldBearing(bearing, pose.heading);
        ShotSolver.PHYSICS_USE_TABLE = true;
        ShotSolver.Method[] m = {ShotSolver.Method.VIRTUAL_GOAL, ShotSolver.Method.PHYSICS};
        double[] wheel = {table.getFlywheelForDistance(d) + 10, 0, 0};
        for (int k = 0; k < 2; k++)
            wheel[k + 1] = new ShotSolver().solve(m[k], pose, v, 0.02, wheel[0], tracking, Double.NaN, TARGET,
                    table, NOMINAL).wheelTarget + 10;
        int loops = noise > 0 ? 15 : 3;
        if (noise > 0) { ShotSolver.TRACK_ALPHA = 0.5; ShotSolver.TRACK_BETA = 0; } // = the old EMA
        for (int i = 0; i < trials; i++) {
            misses[0][i] = miss(tracking, table.getLaunchAngleForDistanceAndFlywheel(d, wheel[0]), wheel[0], pose, v,
                    ShotSolver.AIM_LEAD_S);
            for (int k = 0; k < 2; k++) {
                ShotSolver solver = new ShotSolver();
                ShotSolver.Shot s = null;
                for (int j = 0; j < loops; j++) {
                    Pose2d seen = new Pose2d(v.x + noise * rng.nextGaussian(), v.y + noise * rng.nextGaussian(),
                            v.heading + noise / 40 * rng.nextGaussian());
                    s = solver.solve(m[k], pose, seen, 0.02, wheel[k + 1], s == null ? tracking : s.turretAngle,
                            Double.NaN, TARGET, table, NOMINAL);
                }
                misses[k + 1][i] = s.ready ? miss(s, wheel[k + 1], pose, v) : Double.NaN;
                if (!s.ready) held[k + 1]++;
            }
        }
        double[][] r = new double[3][3];
        for (int k = 0; k < 3; k++) {
            double[] sorted = Arrays.stream(misses[k]).filter(x -> !Double.isNaN(x)).sorted().toArray();
            r[k][0] = sorted.length == 0 ? 0 : Arrays.stream(sorted).average().orElse(0);
            r[k][1] = sorted.length == 0 ? 0 : sorted[(int) (0.95 * (sorted.length - 1))];
            r[k][2] = held[k] / (double) trials;
        }
        return r;
    }

    static void print(String label, double[][] r) {
        StringBuilder sb = new StringBuilder(String.format(Locale.US, "%-34s", label));
        for (int k = 0; k < 3; k++) sb.append(String.format(Locale.US, " | %s %5.1f / %5.1f%s", NAMES[k], r[k][0], r[k][1],
                r[k][2] > 0 ? String.format(Locale.US, " (held %.0f%%)", 100 * r[k][2]) : ""));
        System.out.println(sb);
    }

    // Bearing from (-50, -50) to the cell is (0.862, 0.507); "across" is perpendicular to it.
    static final Object[][] CASES = {
            {"standing still", new Pose2d(-50, -50, 0.5), new Pose2d(0, 0, 0)},
            {"strafing 40 in/s across", new Pose2d(-50, -50, 0.5), new Pose2d(-20.3, 34.5, 0)},
            {"driving 40 in/s away", new Pose2d(-40, -45, 0.5), new Pose2d(-34.5, -20.3, 0)},
            {"driving 40 in/s toward", new Pose2d(-60, -60, 0.5), new Pose2d(34.5, 20.3, 0)},
            {"diagonal 50 in/s, turning 2 rad/s", new Pose2d(-55, -40, 0.2), new Pose2d(35, -35, 2)},
    };

    @Test
    public void physicsHitsWhileMovingAndBeatsTheVirtualGoal() {
        ShotTable2 table = measuredTable();
        System.out.println("miss mean / p95 (in), exact velocity:");
        for (Object[] c : CASES) {
            double[][] r = run(table, (Pose2d) c[1], (Pose2d) c[2], 0, 1);
            print((String) c[0], r);
            // Within 2 in where the hood absorbs the motion; where the wheel has to move far (driving away
            // fast) the model's drag / lift error shows: the true-ball model hits those to 0.3 in.
            assertTrue(c[0] + ": physics " + r[2][0], r[2][0] < (c[0].toString().contains("away") ? 3 : 2));
            assertTrue(c[0] + ": physics held fire " + r[2][2], r[2][2] == 0);
            assertTrue(c[0] + ": virtual goal " + r[1][0], r[1][0] < 10); // the baseline: flat-earth v*t shift
        }
        System.out.println("miss mean / p95 (in), velocity noise 4 in/s per loop, tracker alpha 0.5:");
        for (Object[] c : CASES) {
            double[][] r = run(table, (Pose2d) c[1], (Pose2d) c[2], 4, 100);
            print((String) c[0], r);
            // inside the 14 in cell height; driving away adds the model-error bias above to the noise
            assertTrue(c[0] + ": physics p95 " + r[2][1], r[2][1] < (c[0].toString().contains("away") ? 9 : 7));
        }
    }

    @Test
    public void standingStillAllMethodsAgreeWithTheTable() {
        ShotTable2 table = measuredTable();
        double[][] r = run(table, new Pose2d(-30, -60, 0.3), new Pose2d(0, 0, 0), 0, 1);
        // No SOTM aims the robot centre at the cell, so it is off by the turret offset; the others aren't.
        for (int k = 1; k < 3; k++) assertTrue(NAMES[k] + " " + r[k][0], r[k][0] < 1.5);
    }

    @Test
    public void theShotWaitsForTheTurretAndIsAimedForWhereTheRobotIsThen() {
        ShotTable2 table = measuredTable();
        ShotSolver.PHYSICS_USE_TABLE = true;
        Pose2d pose = new Pose2d(-50, -50, 0.5), v = new Pose2d(-20.3, 34.5, 0);
        double tracking = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, 480, 0, Double.NaN, TARGET, table, NOMINAL).turretAngle;
        double turretNow = tracking + Math.toRadians(60); // the turret is 60 deg off and has to swing over
        double wheel = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, 480, tracking, Double.NaN, TARGET, table, NOMINAL).wheelTarget;

        ShotSolver.Shot s = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, wheel, turretNow, Double.NaN, TARGET, table, NOMINAL);
        double travel = Math.abs(s.turretAngle - turretNow) / ShotSolver.TURRET_RATE;
        assertEquals(ShotSolver.AIM_LEAD_S + travel, s.releaseIn, 0.012);

        double rate = ShotSolver.TURRET_RATE;
        ShotSolver.TURRET_RATE = 1e9; // a solver that thinks the turret is instant
        ShotSolver.Shot naive = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, wheel, turretNow, Double.NaN, TARGET, table, NOMINAL);
        ShotSolver.TURRET_RATE = rate;
        double real = ShotSolver.AIM_LEAD_S + Math.abs(naive.turretAngle - turretNow) / rate;

        double withTravel = miss(s, wheel, pose, v);
        double instant = miss(naive.turretAngle, naive.launchAngle, wheel, pose, v, real);
        System.out.printf(Locale.US, "turret 60 deg off (%.2f s swing): miss %.1f in, ignoring the swing %.1f in%n",
                travel, withTravel, instant);
        assertTrue("with travel " + withTravel, withTravel < 1.5);
        assertTrue("ignoring travel " + instant, instant > 4);
    }

    @Test
    public void theHoodAbsorbsTheMotionAndTheWheelOnlyMovesWhenItRunsOutOfTravel() {
        ShotTable2 table = measuredTable();
        ShotSolver.PHYSICS_USE_TABLE = true;
        Pose2d pose = new Pose2d(-50, -50, 0.5);
        double still = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, STILL, 0.02, 480, 0, Double.NaN, TARGET, table, NOMINAL).wheelTarget;
        Pose2d v = (Pose2d) CASES[1][2]; // strafing 40 in/s across, from the same pose
        ShotSolver.Shot s = new ShotSolver().solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, still, 0, Double.NaN, TARGET, table, NOMINAL);
        // The release point moves a few inches in the latency, so the stationary target shifts a little.
        assertEquals(s.note, still, s.wheelTarget, 8);
        assertTrue(s.note, s.ready);

        // A hood whose flattest angle is steeper than strafing needs at this speed (steeper only lands
        // shorter): the wheel target moves instead, and once the wheel gets there the shot is inside
        // the hood's travel and hits.
        Shooter.hoodSweep = s.launchAngle + Math.toRadians(3);
        ShotSolver solver = new ShotSolver();
        s = solver.solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, still, 0, Double.NaN, TARGET, table, NOMINAL);
        assertTrue("not ready at the old speed: " + s.note, !s.ready);
        assertTrue("moved " + s.wheelTarget + " vs " + still + ": " + s.note, Math.abs(s.wheelTarget - still) > 10);
        double w = s.wheelTarget;
        for (int i = 0; i < 3; i++) s = solver.solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, w, s.turretAngle, Double.NaN, TARGET, table, NOMINAL);
        assertTrue(s.note, s.ready);
        assertTrue(Math.toDegrees(s.launchAngle) + " deg", s.launchAngle >= Shooter.minLaunchAngle() - 1e-9);
        double miss = miss(s, w, pose, v);
        System.out.printf(Locale.US, "hood 3 deg too steep: wheel %.0f -> %.0f in/s, launch %.1f deg, miss %.1f in%n",
                still, w, Math.toDegrees(s.launchAngle), miss);
        assertTrue("miss " + miss, miss < 2);
    }

    @Test
    public void solveIsFastEnoughForTheLoop() {
        ShotTable2 table = measuredTable();
        ShotSolver solver = new ShotSolver(); // one solver across loops: warm starts, like on the robot
        Pose2d pose = new Pose2d(-50, -50, 0.5);
        double total = 0, wheel = table.getFlywheelForDistance(80), turret = 0;
        int n = 400, physicsLoops = 0;
        for (int i = 0; i < n; i++) {
            Pose2d v = new Pose2d(40 * Math.cos(i * 0.05), 40 * Math.sin(i * 0.05), 0);
            pose.x += v.x * 0.02;
            pose.y += v.y * 0.02;
            ShotSolver.Shot s = solver.solve(ShotSolver.Method.PHYSICS, pose, v, 0.02, wheel, turret, Double.NaN, TARGET, table, NOMINAL);
            wheel += Math.max(-15, Math.min(15, s.wheelTarget - wheel)); // the wheel chases its target slowly
            turret = s.turretAngle;
            if (i < 20) continue; // wheel spinning up onto the target
            // This path needs wheel speeds at the table's slow edge at times: those loops hold fire, correctly.
            if (s.method.startsWith("physics")) physicsLoops++;
            total += s.solveMs;
        }
        double mean = total / (n - 20);
        assertTrue("physics on " + physicsLoops + " loops", physicsLoops > 0.9 * (n - 20));
        System.out.printf(Locale.US, "physics solve: %.3f ms mean (desktop JVM)%n", mean);
        assertTrue("mean solve " + mean + " ms", mean < 3);
    }

    /** The tracker follows a 40 in/s step the same in time whatever the loop: 10 ms vs 40 ms loops, read at 40, 80, 120 ms.
     *  Per-loop gains (no scaling) are 21 in/s apart at 40 ms; scaled, 3. */
    @Test
    public void trackerSettlesInTimeNotLoops() {
        ShotSolver.TRACK_ALPHA = 0.45;
        ShotSolver.TRACK_BETA = 0.1;
        double[] dts = {0.01, 0.04};
        double[][] v = new double[2][3];
        for (int j = 0; j < 2; j++) {
            ShotSolver s = new ShotSolver();
            s.track(new Pose2d(0, 0, 0), dts[j]);
            int per = (int) Math.round(0.04 / dts[j]);
            for (int i = 1; i <= 3 * per; i++) {
                s.track(new Pose2d(40, 0, 0), dts[j]);
                if (i % per == 0) v[j][i / per - 1] = s.trackedMotion()[0];
            }
        }
        for (int i = 0; i < 3; i++) assertEquals("at " + 40 * (i + 1) + " ms", v[0][i], v[1][i], 5);
    }
}
