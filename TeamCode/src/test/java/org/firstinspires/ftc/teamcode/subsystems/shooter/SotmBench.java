package org.firstinspires.ftc.teamcode.subsystems.shooter;

import java.lang.reflect.Field;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Consumer;

/**
 * Offline bench on SotmSim (not a unit test: minutes, prints tables). Modes:
 *   compare  - no SOTM / virtual goal / physics, per scenario
 *   ablate   - physics with one modelling feature removed at a time
 *   search   - coordinate descent over the solver's tuning constants
 *   robust   - physics vs mismatched truth (servo speed, latency, noise, drag, wheel dip...)
 *   design   - which table design launch angle scores best
 *   budget   - a perfect world, then one real-world error at a time
 *   gate     - does the solver's expected miss predict the real one (sets MAX_EXPECTED_MISS)
 *   calerr   - one random robot after calibration: true standing miss by distance and hood angle: calerr 1 world
 *   calib    - random true robots: dense measured table vs the model calibrated from 10 shots: calib seeds [worlds]
 *   profile  - flight steps and solve time per loop
 *   debug    - per-loop trace of one scenario: debug seeds scenarioIdx [perfect] [gate] [exitRadius]
 * Run: java ... SotmBench <mode> [seeds]
 */
public class SotmBench {
    static int SEEDS = 6;

    /** Fit a filled-in ShotLog CSV and print the constants to paste into BallFlight (then set
     *  Shooter.USE_MODEL_TABLE). Uses the robot's own EXIT_HEIGHT and hive height, not the sim's. */
    static ShotCalibration readShots(String csv) throws Exception {
        try (java.io.FileReader r = new java.io.FileReader(csv)) { return ShotCalibration.fromCsv(r); }
    }

    /** Fits the shots into BallFlight and POLLEN, prints the constants to paste; returns the rms left (in). */
    static double fit(ShotCalibration cal) {
        BallFlight.Ball b = BallFlight.POLLEN;
        double rms = cal.fit(b, ShotSolver.EXIT_HEIGHT, org.firstinspires.ftc.teamcode.field.BiobuzzField.HIVE_CELL_Z);
        System.out.printf(Locale.US, "%d shots, rms left %.2f in (about the shot scatter means the model fits)%n", cal.shots.size(), rms);
        System.out.printf(Locale.US, "BallFlight.EXIT_EFFICIENCY = %.4f;%nBallFlight.ETA_PER_WHEEL = %.6f;%nBallFlight.ETA_PER_DEG = %.6f;%n"
                        + "BallFlight.LAUNCH_OFFSET_DEG = %.3f;%nPOLLEN cd = %.4f, clMax = %.4f;%n",
                BallFlight.EXIT_EFFICIENCY, BallFlight.ETA_PER_WHEEL, BallFlight.ETA_PER_DEG, BallFlight.LAUNCH_OFFSET_DEG, b.cd, b.clMax);
        return rms;
    }

    /** A CSV as header -> column (blank cells stay ""). */
    static Map<String, List<String>> columns(String path) throws Exception {
        Map<String, List<String>> c = new LinkedHashMap<>();
        try (java.io.BufferedReader r = new java.io.BufferedReader(new java.io.FileReader(path))) {
            String[] head = r.readLine().trim().split("\\s*,\\s*");
            for (String h : head) c.put(h, new ArrayList<>());
            for (String line; (line = r.readLine()) != null; ) {
                String[] f = line.split("\\s*,\\s*", -1);
                for (int i = 0; i < head.length; i++) c.get(head[i]).add(i < f.length ? f[i].trim() : "");
            }
        }
        return c;
    }

    /** White-noise sd over runs of samples: the spread about a centred 11-sample mean (so a steady drive or a slow
     *  drift isn't noise), scaled up for the share the mean itself takes out. */
    static double noiseSd(List<List<Double>> runs) {
        int h = 5, n = 0;
        double ss = 0;
        for (List<Double> x : runs)
            for (int i = h; i + h < x.size(); i++) {
                double m = 0;
                for (int j = i - h; j <= i + h; j++) m += x.get(j);
                double e = x.get(i) - m / (2 * h + 1);
                ss += e * e;
                n++;
            }
        return n == 0 ? Double.NaN : Math.sqrt(ss / n / (1 - 1.0 / (2 * h + 1)));
    }

    /** From a NoiseTester file: {velocity sd per axis (in/s), heading-rate sd (rad/s), wheel reading sd (in/s),
     *  loop time 5th and 95th percentile (s)}. Velocity is the noisier of parked and driving. */
    static double[] noise(Map<String, List<String>> c) {
        List<String> ph = c.get("phase"), ts = c.get("Timestamp");
        double vel = 0;
        List<List<Double>> om = new ArrayList<>(), wh = new ArrayList<>();
        for (String phase : new String[]{"parked", "driving"}) {
            List<List<Double>> v = new ArrayList<>();
            for (String axis : new String[]{"vx", "vy"}) v.addAll(runs(c, axis, i -> ph.get(i).equals(phase)));
            double sd = noiseSd(v);
            if (sd > vel) vel = sd;
            om.addAll(runs(c, "omega", i -> ph.get(i).equals(phase)));
        }
        List<String> raw = c.get("wheelRaw"), target = c.get("wheelTarget");
        wh.addAll(runs(c, "wheelRaw", i -> Math.abs(Double.parseDouble(raw.get(i)) - Double.parseDouble(target.get(i))) < 30));
        List<Double> dt = new ArrayList<>();
        for (int i = 1; i < ts.size(); i++) dt.add(Double.parseDouble(ts.get(i)) - Double.parseDouble(ts.get(i - 1)));
        java.util.Collections.sort(dt);
        return new double[]{vel, noiseSd(om), noiseSd(wh), dt.get(dt.size() / 20), dt.get(dt.size() * 19 / 20)};
    }

    /** The column split into runs of consecutive rows that pass keep. */
    static List<List<Double>> runs(Map<String, List<String>> c, String col, java.util.function.IntPredicate keep) {
        List<List<Double>> out = new ArrayList<>();
        List<Double> cur = null;
        List<String> x = c.get(col);
        for (int i = 0; i < x.size(); i++) {
            if (!keep.test(i)) { cur = null; continue; }
            if (cur == null) out.add(cur = new ArrayList<>());
            cur.add(Double.parseDouble(x.get(i)));
        }
        return out;
    }

    /** Sd of a standing shot's offset from the world's ball, speed and angle scatter alone, at the logged shots. */
    static double scatterSd(SotmSim.World w, ShotCalibration cal, java.util.Random rng) {
        double ss = 0;
        int n = 0;
        for (ShotCalibration.Shot s : cal.shots) {
            double c0 = SotmSim.trueCarry(w, s.launch, s.wheel, w.ball);
            if (Double.isNaN(c0)) continue;
            for (int k = 0; k < 20; k++) {
                double c = SotmSim.trueCarry(w, s.launch + w.pitchScatter * rng.nextGaussian(),
                        s.wheel * (1 + w.speedScatter * rng.nextGaussian()), SotmSim.scattered(w, rng));
                if (!Double.isNaN(c)) { ss += (c - c0) * (c - c0); n++; }
            }
        }
        return Math.sqrt(ss / Math.max(1, n));
    }

    /**
     * The robot's own sim: the fitted model as truth and as the solver's model, the hood's real range, the measured
     * noise, feed delay and shot scatter. Then searches the solver constants for it and prints what to paste.
     * Odometry lag and pose bias can't be measured without ground truth: they keep the sim's defaults.
     */
    static void tune(String noiseCsv, String shotsCsv) throws Exception {
        ShotCalibration cal = readShots(shotsCsv);
        double rms = fit(cal);
        List<Double> delays = new ArrayList<>();
        for (String d : columns(shotsCsv).getOrDefault("feedDelay", new ArrayList<>())) if (!d.isEmpty()) delays.add(Double.parseDouble(d));
        SotmSim.World w = tuneWorld(cal, rms, noise(columns(noiseCsv)), delays, BallFlight.POLLEN);
        Map<String, Double> best = guard(w, search(w, feedRow(w)), m("FEED_LATENCY_S", FEED_DEFAULT));
        System.out.println("--- paste: BallFlight constants above, then ---");
        for (Map.Entry<String, Double> e : best.entrySet())
            System.out.printf(Locale.US, "%s.%s = %s;%n", e.getKey().startsWith("Turret.") ? "Turret" : "ShotSolver",
                    e.getKey().replace("Turret.", ""), e.getValue() >= 1e8 ? "Double.POSITIVE_INFINITY" : e.getValue());
    }

    static final double FEED_DEFAULT = ShotSolver.FEED_LATENCY_S;

    /** The solver's one feed latency, around the copy's: later balls leave at it, first balls the extra later. */
    static Object[] feedRow(SotmSim.World w) {
        double f = w.feedLatency;
        return new Object[]{"FEED_LATENCY_S", new double[]{f - 0.02, f, f + 0.02, f + 0.04, f + 0.06}};
    }

    /** The robot's sim from what was measured: the fit already in BallFlight / POLLEN, its rms, the noise() numbers
     *  and the first-ball feed delays (s); feedRow() then offers the solver latencies around them. */
    static SotmSim.World tuneWorld(ShotCalibration cal, double rms, double[] nz, List<Double> delays, BallFlight.Ball b) {
        SotmSim.World w = new SotmSim.World();
        SotmSim.TABLE_LAUNCH_DEG = Math.toDegrees((Shooter.minLaunchAngle() + Shooter.maxLaunchAngle()) / 2);
        w.ball = new BallFlight.Ball(b.diameterIn, b.massKg, b.cd, b.clPerSpin, b.clMax);
        w.modelBall = new BallFlight.Ball(b.diameterIn, b.massKg, b.cd, b.clPerSpin, b.clMax);
        // BallFlight's hood term is about ETA_REF_DEG, the sim's about TABLE_LAUNCH_DEG: same line, moved origin.
        w.eta = BallFlight.EXIT_EFFICIENCY + BallFlight.ETA_PER_DEG * (SotmSim.TABLE_LAUNCH_DEG - BallFlight.ETA_REF_DEG);
        w.modelEta = BallFlight.EXIT_EFFICIENCY;
        w.etaSlope = w.modelEtaPerWheel = BallFlight.ETA_PER_WHEEL;
        w.etaPerDeg = w.modelEtaPerDeg = BallFlight.ETA_PER_DEG;
        w.launchOffsetDeg = w.modelOffsetDeg = BallFlight.LAUNCH_OFFSET_DEG;
        w.spinRatio = w.modelSpin = BallFlight.SPIN_RATIO;

        w.velNoise = nz[0];
        w.omegaNoise = nz[1];
        w.wheelNoise = nz[2];
        w.loopMin = nz[3];
        w.loopMax = nz[4];
        if (!delays.isEmpty()) {
            delays = new ArrayList<>(delays);
            java.util.Collections.sort(delays);
            // Measured on first balls: the rest leave the sim's first-ball extra sooner. The solver's one latency
            // for all of them is left to search(), around these.
            w.feedLatency = Math.max(0.02, delays.get(delays.size() / 2) - w.firstBallExtra);
        }
        // The rms left after the fit is scatter plus the 1 in reading, made unbiased for the 6 fitted parameters.
        int n = cal.shots.size();
        double want = Math.sqrt(Math.max(0, rms * rms * n / Math.max(1, n - 6) - SotmSim.CAL_READ_SIGMA * SotmSim.CAL_READ_SIGMA));
        double k = want / scatterSd(w, cal, new java.util.Random(1));
        w.cdScatter *= k; w.clScatter *= k; w.speedScatter *= k; w.pitchScatter *= k; w.yawScatter *= k;
        System.out.printf(Locale.US, "noise: velocity %.2f in/s, heading rate %.3f rad/s, wheel %.1f in/s, loop %.3f..%.3f s,"
                        + " feed delay %s, shot scatter %.2f in (x%.2f the sim's default)%n", w.velNoise, w.omegaNoise, w.wheelNoise,
                w.loopMin, w.loopMax, delays.isEmpty() ? "not logged" : String.format(Locale.US, "%.3f s (%d balls)", w.feedLatency + w.firstBallExtra, delays.size()), want, k);
        return w;
    }

    /** Mean and 95% interval of per-robot rates (robots differ far more than balls do). */
    static String ci(double[] x) {
        double m = 0, v = 0;
        for (double a : x) m += a;
        m /= x.length;
        for (double a : x) v += (a - m) * (a - m);
        double h = 1.96 * Math.sqrt(v / Math.max(1, x.length - 1) / x.length);
        return String.format(Locale.US, "%5.1f%% +/- %4.1f", 100 * m, 100 * h);
    }

    /** Make rate on unseen robots from..to, each with an exact table, a team-tuned table and its 30-ball
     *  calibrated model; noise: also draw each robot's noise instead of the defaults the solver was tuned on. */
    static void make(int from, int to, boolean noise) {
        String[] names = {"exact dense table", "team dense table", "calibrated model"};
        int n = to - from + 1;
        double[][] per = new double[3][n];
        SotmSim.Result[] all = {new SotmSim.Result(), new SotmSim.Result(), new SotmSim.Result()};
        for (int k = from; k <= to; k++) {
            SotmSim.World w = SotmSim.randomWorld(k);
            if (noise) SotmSim.randomNoise(w, k);
            SotmSim.Result[] r = new SotmSim.Result[3];
            r[0] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, SotmSim.measureTable(w), SEEDS, null);
            r[1] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, SotmSim.measureTableNoisy(w, new java.util.Random(k), DENSE_BALLS), SEEDS, null);
            SotmSim.calibrate(w, new java.util.Random(k));
            r[2] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, SotmSim.modelTable(w), SEEDS, null);
            for (int i = 0; i < 3; i++) { per[i][k - from] = r[i].hitRate(); all[i].add(r[i]); }
            System.out.printf(Locale.US, "robot %3d  exact %5.1f%%  team %5.1f%%  calibrated %5.1f%%%n", k,
                    100 * r[0].hitRate(), 100 * r[1].hitRate(), 100 * r[2].hitRate());
        }
        System.out.printf(Locale.US, "%d robots x %d seeds%s:%n", n, SEEDS, noise ? ", each with its own noise" : "");
        for (int i = 0; i < 3; i++)
            System.out.printf(Locale.US, "  %-18s make %s  worst robot %5.1f%%  median miss %.2f in  first %.2f s%n", names[i], ci(per[i]),
                    100 * java.util.Arrays.stream(per[i]).min().orElse(0), all[i].pMiss(0.5), all[i].meanFirst());
    }

    /** A NoiseTester file for a sim robot: 400 parked loops, then 1100 driving at 35 in/s, with its noise. */
    static String noiseLog(SotmSim.World w, java.util.Random rng) throws Exception {
        java.io.File f = java.io.File.createTempFile("Noise_", ".csv");
        f.deleteOnExit();
        try (java.io.PrintWriter p = new java.io.PrintWriter(f)) {
            p.println("Timestamp,phase,vx,vy,omega,wheelRaw,wheelTarget");
            double t = 0;
            for (int i = 0; i < 1500; i++) {
                t += w.loopMin + (w.loopMax - w.loopMin) * rng.nextDouble();
                boolean dr = i >= 400;
                p.printf(Locale.US, "%.4f,%s,%.3f,%.3f,%.4f,%.2f,450%n", t, dr ? "driving" : "parked", (dr ? 35 : 0) + w.velNoise * rng.nextGaussian(),
                        w.velNoise * rng.nextGaussian(), w.omegaNoise * rng.nextGaussian(), 450 + w.wheelNoise * rng.nextGaussian());
            }
        }
        return f.getPath();
    }

    /**
     * Does tune help the robot it measured? Per unseen robot with its own noise: its 30-ball session and a NoiseTester
     * file, through tune's pipeline (fit, noise, feed delay, scatter, search on the copy), then the defaults and the
     * tuned constants scored on the TRUE robot, which has structure the copy lacks (odometry lag, pose bias, ...).
     */
    static void tunecheck(int from, int to) throws Exception {
        int n = to - from + 1;
        double[] def = new double[n], tun = new double[n], gain = new double[n];
        double feed0 = ShotSolver.FEED_LATENCY_S;
        for (int k = from; k <= to; k++) {
            java.util.Random rng = new java.util.Random(k * 101L);
            SotmSim.World truth = SotmSim.randomNoise(SotmSim.randomWorld(k), k);
            ShotCalibration cal = new ShotCalibration();
            double rms = SotmSim.calibrate(truth, new java.util.Random(k), cal);
            List<Double> delays = new ArrayList<>();
            for (int i = 0; i < 13; i++) delays.add(truth.feedLatency + truth.firstBallExtra + truth.feedJitter * rng.nextGaussian());
            SotmSim.World copy = tuneWorld(cal, rms, noise(columns(noiseLog(truth, rng))), delays, truth.modelBall);
            Map<String, Double> defaults = m("FEED_LATENCY_S", feed0);
            Map<String, Double> best = guard(copy, search(copy, feedRow(copy)), defaults);
            ShotSolver.FEED_LATENCY_S = feed0;
            ShotTable2 table = SotmSim.modelTable(truth);
            SotmSim.SEED_OFFSET = 500; // the true robot on runs neither the search nor the guard used
            SotmSim.Result[] r = new SotmSim.Result[2];
            with(defaults, () -> r[0] = SotmSim.suite(SotmSim.Aim.PHYSICS, truth, table, SEEDS, null));
            with(best, () -> r[1] = SotmSim.suite(SotmSim.Aim.PHYSICS, truth, table, SEEDS, null));
            SotmSim.SEED_OFFSET = 0;
            SotmSim.Result r0 = r[0], r1[] = {r[1]};
            int i = k - from;
            def[i] = r0.hitRate(); tun[i] = r1[0].hitRate(); gain[i] = tun[i] - def[i];
            System.out.printf(Locale.US, "TUNECHECK robot %3d  vel %.1f lag %.3f feed %.3f wheel %.1f | defaults %5.1f%%  tuned %5.1f%%  %s%n", k,
                    truth.velNoise, truth.odomLag, truth.feedLatency, truth.wheelNoise, 100 * def[i], 100 * tun[i], best);
        }
        System.out.printf(Locale.US, "TUNECHECK %d robots x %d seeds: defaults %s  tuned %s  gain %s%n", n, SEEDS, ci(def), ci(tun), ci(gain));
    }

    public static void main(String[] args) throws Exception {
        String mode = args.length > 0 ? args[0] : "compare";
        if (mode.equals("fit")) { fit(readShots(args[1])); return; }
        if (mode.equals("tunecheck")) { if (args.length > 3) SEEDS = Integer.parseInt(args[3]); ShotSolver.TURRET_OFFSET_X = -4; SotmSim.centreHood(); tunecheck(Integer.parseInt(args[1]), Integer.parseInt(args[2])); return; }
        if (mode.equals("tune")) { if (args.length > 3) SEEDS = Integer.parseInt(args[3]); tune(args[1], args[2]); return; }
        if (args.length > 1) SEEDS = Integer.parseInt(args[1]);
        ShotSolver.TURRET_OFFSET_X = -4;
        double[] savedHood = SotmSim.centreHood();
        try {
            switch (mode) {
                case "compare": compare(); break;
                case "ablate": ablate(); break;
                case "search": search(new SotmSim.World()); break;
                case "make": make(Integer.parseInt(args[2]), Integer.parseInt(args[3]), args.length > 4 && args[4].equals("noisy")); break;
                case "robust": robust(); break;
                case "design": design(); break;
                case "budget": budget(); break;
                case "gate": gate(); break;
                case "calib": {
                    // calib seeds [worlds] [hood fractions, e.g. 0,0.5,1] [ETA_PER_DEG prior sigma, ~0 = not fitted] [balls per setting] [exact]
                    calArgs(args);
                    calib(args.length > 2 ? Integer.parseInt(args[2]) : 12);
                    break;
                }
                case "calerr": calArgs(args); calerr(Integer.parseInt(args[2])); break;
                case "profile": {
                    with(m("MAX_EXPECTED_MISS", 1e9), () -> {
                        SotmSim.Result r = eval(SotmSim.Aim.PHYSICS, new SotmSim.World(), null);
                        System.out.printf(Locale.US, "  %.0f flight steps/solve, %.3f ms mean, %.2f ms max%n  %s%n", r.stepsPerSolve(), r.meanSolveMs(), r.maxSolve, r.row());
                    });
                    break;
                }
                case "debug": {
                    SotmSim.DEBUG = true;
                    SotmSim.DEBUG_WINDOW = 3.0;
                    if (args.length > 5) ShotSolver.EXIT_RADIUS = Double.parseDouble(args[5]); // before the World copies it
                    boolean perfect = args.length > 3 && args[3].equals("perfect");
                    SotmSim.World w = perfect ? perfect() : new SotmSim.World();
                    if (perfect) { ShotSolver.AIM_LEAD_S = 0.01; Turret.LEAD_LOOPS = 0; }
                    ShotSolver.MAX_EXPECTED_MISS = args.length > 4 ? Double.parseDouble(args[4]) : ShotSolver.MAX_EXPECTED_MISS;
                    ShotTable2 t = SotmSim.measureTable(w);
                    int i = args.length > 2 ? Integer.parseInt(args[2]) : 1;
                    SotmSim.Scenario sc = SotmSim.scenarios(1000).get(i);
                    System.out.println(sc.name + " d " + Math.hypot(sc.start.x - SotmSim.TARGET.x, sc.start.y - SotmSim.TARGET.y)
                            + " table " + t.getFlywheelForDistance(70) + " range " + java.util.Arrays.toString(t.getFlywheelRange(70))
                            + " hood " + Math.toDegrees(Shooter.minLaunchAngle()) + ".." + Math.toDegrees(Shooter.maxLaunchAngle()));
                    for (SotmSim.Aim a : SotmSim.Aim.values()) {
                        System.out.println(a);
                        SotmSim.run(a, w, sc, t, 1);
                    }
                    break;
                }
                default: throw new IllegalArgumentException(mode);
            }
        } finally {
            SotmSim.restoreHood(savedHood);
        }
    }

    static SotmSim.Result eval(SotmSim.Aim aim, SotmSim.World w, SotmSim.Result[] per) {
        ShotTable2 table = SotmSim.measureTable(w);
        return SotmSim.suite(aim, w, table, SEEDS, per);
    }

    /** Hit rate, less 5% per second to the first shot and 1% per inch of median miss (a smoother signal than hits). */
    static double score(SotmSim.Result r) {
        return r.hitRate() - 0.05 * (Double.isNaN(r.meanFirst()) ? 3 : r.meanFirst()) - 0.01 * (r.fired == 0 ? 30 : Math.min(30, r.pMiss(0.5)));
    }

    static void compare() {
        SotmSim.World w = new SotmSim.World();
        int n = SotmSim.scenarioCount();
        for (SotmSim.Aim aim : SotmSim.Aim.values()) {
            SotmSim.Result[] per = new SotmSim.Result[n];
            long t0 = System.nanoTime();
            SotmSim.Result all = eval(aim, w, per);
            System.out.printf(Locale.US, "%n== %s  (%d runs, %.1f s)%n", aim, all.runs, (System.nanoTime() - t0) / 1e9);
            for (int i = 0; i < n; i++) System.out.printf(Locale.US, "  %-24s %s%n", SotmSim.scenarioName(i), per[i].row());
            System.out.printf(Locale.US, "  %-24s %s%n", "ALL", all.row());
            if (all.solves > 0)
                System.out.printf(Locale.US, "  solve %.3f ms mean, %.2f ms max, %.0f flight steps/solve%n",
                        all.meanSolveMs(), all.maxSolve, all.stepsPerSolve());
        }
    }

    /** Sets static fields by name for the duration of r, then restores them. */
    static void with(Map<String, Double> set, Runnable r) {
        Map<Field, Double> saved = new LinkedHashMap<>();
        try {
            for (Map.Entry<String, Double> e : set.entrySet()) {
                String k = e.getKey();
                Field f = k.startsWith("Turret.") ? Turret.class.getField(k.substring(7)) : ShotSolver.class.getField(k);
                saved.put(f, f.getDouble(null));
                f.setDouble(null, e.getValue());
            }
            r.run();
        } catch (ReflectiveOperationException ex) {
            throw new RuntimeException(ex);
        } finally {
            try { for (Map.Entry<Field, Double> e : saved.entrySet()) e.getKey().setDouble(null, e.getValue()); }
            catch (IllegalAccessException ex) { throw new RuntimeException(ex); }
        }
    }

    static Map<String, Double> m(Object... kv) {
        Map<String, Double> map = new LinkedHashMap<>();
        for (int i = 0; i < kv.length; i += 2) map.put((String) kv[i], ((Number) kv[i + 1]).doubleValue());
        return map;
    }

    static void ablate() {
        SotmSim.World w = new SotmSim.World();
        Object[][] rows = {
                {"full model", m()},
                {"aim lead = feed latency (old)", m("AIM_LEAD_S", ShotSolver.FEED_LATENCY_S)},
                {"no aim lead", m("AIM_LEAD_S", 0)},
                {"constant velocity (no accel)", m("ACCEL_GAIN", 0)},
                {"EMA velocity (beta 0)", m("TRACK_BETA", 0, "TRACK_ALPHA", 0.5)},
                {"raw velocity", m("TRACK_BETA", 0, "TRACK_ALPHA", 1)},
                {"no odometry latency comp", m("ODOMETRY_LATENCY_S", 0)},
                {"wheel not predicted", m("WHEEL_TAU_S", 1e9)},
                {"raw wheel reading", m("WHEEL_FILTER", 1)},
                {"no expected-miss gate", m("MAX_EXPECTED_MISS", 1e9)},
                {"fire only when servos arrived", m("FIRE_LEAD_S", 0.005)},
                {"no servo-arrival gate", m("FIRE_LEAD_S", 1e9)},
        };
        for (Object[] row : rows) {
            @SuppressWarnings("unchecked") Map<String, Double> set = (Map<String, Double>) row[1];
            with(set, () -> {
                SotmSim.Result r = eval(SotmSim.Aim.PHYSICS, w, null);
                System.out.printf(Locale.US, "%-32s %s  J %.3f%n", row[0], r.row(), score(r));
            });
        }
    }

    /** A knob moves only when that beats where it is by this much score (~ make-rate points / 100): the search picks
     *  the best of many noisy scores, and a tie broken by noise is a change for nothing. */
    static double SEARCH_MARGIN = 0.015;

    /** Coordinate search of the solver constants on w, two passes; extra: more {name, values} rows. */
    static Map<String, Double> search(SotmSim.World w, Object[]... extra) {
        Object[][] base = {
                {"MAX_EXPECTED_MISS", new double[]{3, 3.5, 4, 4.5, 5, 6, 1e9}},
                {"AIM_LEAD_S", new double[]{0.0, 0.01, 0.02, 0.03, 0.04, 0.05, 0.06}},
                {"Turret.LEAD_LOOPS", new double[]{0, 0.5, 1}},
                {"VEL_DEADBAND", new double[]{0, 3, 6, 9, 12}},
                {"TRACK_ALPHA", new double[]{0.3, 0.45, 0.6, 0.75, 0.9}},
                {"TRACK_BETA", new double[]{0, 0.02, 0.05, 0.1, 0.2}},
                {"ACCEL_GAIN", new double[]{0, 0.5, 1}},
                {"ODOMETRY_LATENCY_S", new double[]{0, 0.01, 0.02, 0.03}},
                {"WHEEL_FILTER", new double[]{0.2, 0.5, 0.7, 1}},
                {"WHEEL_TAU_S", new double[]{0.04, 0.07, 0.1, 1e9}},
                {"FIRE_LEAD_S", new double[]{0.02, 0.04, 0.06, 0.09}},
                {"HOOD_MARGIN_DEG", new double[]{1.5, 3, 4.5}},
        };
        Object[][] grid = java.util.Arrays.copyOf(base, base.length + extra.length);
        System.arraycopy(extra, 0, grid, base.length, extra.length);
        Map<String, Double> best = new LinkedHashMap<>();
        best.put("MAX_EXPECTED_MISS", 1e9); // start ungated: a gate that blocks every shot makes every other knob score the same
        for (int pass = 0; pass < 2; pass++) {
            for (Object[] g : grid) {
                String name = (String) g[0];
                double[] j0 = new double[1];
                with(best, () -> j0[0] = score(eval(SotmSim.Aim.PHYSICS, w, null)));
                double bestV = Double.NaN, bestJ = -1e9;
                StringBuilder line = new StringBuilder(String.format(Locale.US, "pass %d %-20s now %.3f", pass, name, j0[0]));
                for (double val : (double[]) g[1]) {
                    Map<String, Double> set = new LinkedHashMap<>(best);
                    set.put(name, val);
                    double[] j = new double[1];
                    SotmSim.Result[] keep = new SotmSim.Result[1];
                    with(set, () -> { keep[0] = eval(SotmSim.Aim.PHYSICS, w, null); j[0] = score(keep[0]); });
                    line.append(String.format(Locale.US, "  %s:%.3f(%.0f%%,%.2fs)", val >= 1e8 ? "inf" : String.valueOf(val), j[0],
                            100 * keep[0].hitRate(), keep[0].meanFirst()));
                    if (j[0] > bestJ + 1e-9) { bestJ = j[0]; bestV = val; }
                }
                if (bestJ > j0[0] + SEARCH_MARGIN) best.put(name, bestV);
                System.out.println(line);
                System.out.printf(Locale.US, "    -> %s = %s%n", name, best.containsKey(name) ? best.get(name) : "unchanged");
            }
        }
        System.out.println("best: " + best);
        with(best, () -> System.out.println("best config: " + eval(SotmSim.Aim.PHYSICS, w, null).row()));
        return best;
    }

    /** The search flatters its own pick: keep it only if it beats the defaults on seeds it never saw. */
    static Map<String, Double> guard(SotmSim.World w, Map<String, Double> best, Map<String, Double> defaults) {
        int saved = SotmSim.SEED_OFFSET;
        SotmSim.SEED_OFFSET = 1000;
        double[] j = new double[2];
        with(defaults, () -> j[0] = score(eval(SotmSim.Aim.PHYSICS, w, null)));
        with(best, () -> j[1] = score(eval(SotmSim.Aim.PHYSICS, w, null)));
        SotmSim.SEED_OFFSET = saved;
        System.out.printf(Locale.US, "guard on fresh seeds: defaults %.3f, tuned %.3f -> %s%n", j[0], j[1], j[1] > j[0] ? "tuned" : "defaults");
        return j[1] > j[0] ? best : defaults;
    }

    /** Does the expected-miss estimate predict the real miss? Ungated shots, binned by the estimate when fed. */
    static void gate() {
        with(m("MAX_EXPECTED_MISS", 1e9), () -> {
            SotmSim.Result r = eval(SotmSim.Aim.PHYSICS, new SotmSim.World(), null);
            double[] edges = {0, 2.5, 3, 3.5, 4, 4.5, 5, 6, 8, 1e9};
            double sx = 0, sy = 0, sxx = 0, syy = 0, sxy = 0; int n = 0;
            for (int b = 0; b + 1 < edges.length; b++) {
                List<Double> in = new ArrayList<>();
                for (int i = 0; i < r.misses.size(); i++) {
                    double e = r.predicted.get(i), y = r.misses.get(i);
                    if (!(e >= edges[b] && e < edges[b + 1])) continue;
                    in.add(y);
                }
                if (in.isEmpty()) continue;
                double hit = in.stream().filter(y -> y <= 2.0).count() / (double) in.size();
                System.out.printf(Locale.US, "  em %4.1f..%-4s n %4d  mean miss %5.2f  hit %5.1f%%%n", edges[b],
                        edges[b + 1] > 1e8 ? "inf" : String.valueOf(edges[b + 1]), in.size(), in.stream().mapToDouble(Double::doubleValue).average().orElse(0), 100 * hit);
            }
            for (int i = 0; i < r.misses.size(); i++) {
                double e = r.predicted.get(i), y = Math.min(30, r.misses.get(i));
                if (Double.isNaN(e)) continue;
                sx += e; sy += y; sxx += e * e; syy += y * y; sxy += e * y; n++;
            }
            double cov = sxy / n - sx / n * sy / n, corr = cov / Math.sqrt((sxx / n - sx * sx / n / n) * (syy / n - sy * sy / n / n));
            System.out.printf(Locale.US, "  correlation(expected, real) %.2f over %d shots (%d fired without an estimate)%n", corr, n, r.misses.size() - n);
        });
    }

    /**
     * The table-replacement check. Per random true robot (structure the model lacks, see SotmSim.World):
     * the dense standing table it would take an afternoon to measure, the nominal model's table, and the
     * model fitted to one 10-shot calibration session. First half of the worlds tunes, second half holds out.
     */
    static void calib(int worlds) {
        String[] names = {"exact dense table", "team dense table", "nominal model", "calibrated model"};
        int m = names.length;
        SotmSim.Result[][] sum = new SotmSim.Result[2][m];
        for (SotmSim.Result[] g : sum) for (int i = 0; i < m; i++) g[i] = new SotmSim.Result();
        double[][] ss = new double[2][m], worst = new double[2][m], refused = new double[2][m];
        System.out.println("world  true eta/offset/Cd/spin -> fitted eta/offset/Cd | fit rms | standing rms (in): exact, team, nominal, calibrated | hit %, same order");
        for (int k = 1; k <= worlds; k++) {
            SotmSim.World w = SotmSim.randomWorld(k);
            ShotTable2[] t = new ShotTable2[m];
            t[0] = SotmSim.measureTable(w);
            t[1] = SotmSim.measureTableNoisy(w, new java.util.Random(1000 + k), DENSE_BALLS);
            t[2] = SotmSim.modelTable(w);
            SotmSim.Result[] r = new SotmSim.Result[m];
            double[][] e = new double[m][];
            for (int i = 0; i < 3; i++) { e[i] = SotmSim.standingError(w, t[i]); if (SEEDS > 0) r[i] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, t[i], SEEDS, null); }
            double rms = SotmSim.calibrate(w, new java.util.Random(k));
            t[3] = SotmSim.modelTable(w);
            e[3] = SotmSim.standingError(w, t[3]);
            if (SEEDS > 0) r[3] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, t[3], SEEDS, null);
            int g = k <= worlds / 2 ? 0 : 1;
            StringBuilder hits = new StringBuilder();
            for (int i = 0; i < m; i++) {
                ss[g][i] += e[i][0] * e[i][0];
                worst[g][i] = Math.max(worst[g][i], e[i][1]);
                refused[g][i] += e[i][2];
                if (SEEDS > 0) { sum[g][i].add(r[i]); hits.append(String.format(Locale.US, " %5.1f", 100 * r[i].hitRate())); }
            }
            System.out.printf(Locale.US, "%3d%s  %.3f/%+.1f/%.2f/%.2f -> %.3f/%+.1f/%.2f | %4.1f | %4.1f %4.1f %5.1f %4.1f |%s%n",
                    k, g == 0 ? " " : "*", w.eta, w.launchOffsetDeg, w.ball.cd, w.spinRatio, w.modelEta, w.modelOffsetDeg, w.modelBall.cd, rms,
                    e[0][0], e[1][0], e[2][0], e[3][0], hits);
        }
        for (int g = 0; g < 2; g++) {
            int n = g == 0 ? worlds / 2 : worlds - worlds / 2;
            System.out.println(g == 0 ? "tuning worlds:" : "held-out worlds (*):");
            for (int i = 0; i < m; i++)
                System.out.printf(Locale.US, "  %-18s standing rms %5.2f worst %5.1f in, refused %4.1f%% | %s%n", names[i], Math.sqrt(ss[g][i] / n),
                        worst[g][i], 100 * refused[g][i] / n, SEEDS > 0 ? sum[g][i].row() : "");
        }
    }

    /** Balls a team fires per row when measuring the dense table by eye. */
    static int DENSE_BALLS = 3;

    static void calArgs(String[] args) {
        if (args.length > 3) SotmSim.CAL_HOOD = java.util.Arrays.stream(args[3].split(",")).mapToDouble(Double::parseDouble).toArray();
        if (args.length > 4) ShotCalibration.PRIOR_SIGMA[5] = Double.parseDouble(args[4]);
        if (args.length > 5) SotmSim.CAL_BALLS = Integer.parseInt(args[5]);
        if (args.length > 6) SotmSim.CAL_NOISY = !args[6].equals("exact");
        if (args.length > 7) ShotCalibration.PRIOR_SIGMA[6] = Double.parseDouble(args[7]);
        if (args.length > 8) SotmSim.STANDING_FROM = Double.parseDouble(args[8]);
    }

    static void calerr(int k) {
        SotmSim.World w = SotmSim.randomWorld(k);
        SotmSim.DEBUG = true;
        System.out.println("exact dense table, nominal model, through the solver:");
        SotmSim.standingError(w, SotmSim.measureTable(w));
        SotmSim.DEBUG = false;
        System.out.printf(Locale.US, "rms %.1f in%n", SotmSim.calibrate(w, new java.util.Random(k)));
        SotmSim.DEBUG = true;
        System.out.println("calibrated model and its table, through the solver:");
        SotmSim.standingError(w, SotmSim.modelTable(w));
        SotmSim.DEBUG = false;
        double lo = Shooter.minLaunchAngle(), hi = Shooter.maxLaunchAngle();
        System.out.print("dist ");
        for (double p = lo; p <= hi + 1e-9; p += (hi - lo) / 4) System.out.printf(Locale.US, "  %5.1fdeg", Math.toDegrees(p));
        System.out.println("   (true standing miss, in, at the speed the calibrated model picks)");
        for (double d = 30; d <= 160; d += 10) {
            System.out.printf(Locale.US, "%4.0f ", d);
            for (double p = lo; p <= hi + 1e-9; p += (hi - lo) / 4) {
                double flight = d - w.exitRadius, a = 100, b = 1500;
                w.useModel();
                for (int i = 0; i < 40; i++) {
                    double mid = (a + b) / 2, c = ShotCalibration.carry(p, mid, w.modelBall, ShotSolver.EXIT_HEIGHT, SotmSim.TARGET.z);
                    if (Double.isNaN(c) || c < flight) a = mid; else b = mid;
                }
                double c = SotmSim.trueCarry(w, p, (a + b) / 2, w.ball);
                System.out.printf(Locale.US, "  %+8.1f", c - flight);
            }
            System.out.println();
        }
    }

    static void robust() {
        List<Object[]> rows = new ArrayList<>();
        rows.add(new Object[]{"nominal world", (Consumer<SotmSim.World>) x -> {}});
        for (double f : new double[]{0.6, 0.75, 1.0}) rows.add(new Object[]{"turret speed x" + f, (Consumer<SotmSim.World>) x -> x.turretRate = f * Turret.SERVO_TYPE.speed});
        for (double l : new double[]{0.06, 0.14, 0.18}) rows.add(new Object[]{"feed latency " + l, (Consumer<SotmSim.World>) x -> x.feedLatency = l});
        for (double j : new double[]{0.0, 0.03}) rows.add(new Object[]{"feed jitter " + j, (Consumer<SotmSim.World>) x -> x.feedJitter = j});
        for (double l : new double[]{0.0, 0.04, 0.06}) rows.add(new Object[]{"odometry lag " + l, (Consumer<SotmSim.World>) x -> x.odomLag = l});
        for (double nz : new double[]{0, 6, 10}) rows.add(new Object[]{"velocity noise " + nz, (Consumer<SotmSim.World>) x -> x.velNoise = nz});
        for (double d : new double[]{0.0, 0.03, 0.05}) rows.add(new Object[]{"servo delay " + d, (Consumer<SotmSim.World>) x -> x.servoDelay = d});
        for (double cd : new double[]{0.30, 0.45}) rows.add(new Object[]{"true Cd " + cd, (Consumer<SotmSim.World>) x -> x.ball.cd = cd});
        for (double sc : new double[]{0.0, 0.08}) rows.add(new Object[]{"Cd scatter " + sc, (Consumer<SotmSim.World>) x -> x.cdScatter = sc});
        for (double dip : new double[]{0, 80}) rows.add(new Object[]{"wheel dip " + dip, (Consumer<SotmSim.World>) x -> x.wheelDip = dip});
        for (double nz : new double[]{0, 10}) rows.add(new Object[]{"wheel noise " + nz, (Consumer<SotmSim.World>) x -> x.wheelNoise = nz});
        for (double tau : new double[]{0.04, 0.15}) rows.add(new Object[]{"wheel tau " + tau, (Consumer<SotmSim.World>) x -> x.wheelTau = tau});
        rows.add(new Object[]{"exit radius 5 in (modelled)", (Consumer<SotmSim.World>) x -> { x.exitRadius = 5; ShotSolver.EXIT_RADIUS = 5; }});
        rows.add(new Object[]{"exit radius 5 in (unmodelled)", (Consumer<SotmSim.World>) x -> x.exitRadius = 5});
        rows.add(new Object[]{"loop 30-45 ms", (Consumer<SotmSim.World>) x -> { x.loopMin = 0.03; x.loopMax = 0.045; }});
        rows.add(new Object[]{"pose bias 3 in", (Consumer<SotmSim.World>) x -> x.poseBias = 3});
        for (Object[] row : rows) {
            SotmSim.World w = new SotmSim.World();
            @SuppressWarnings("unchecked") Consumer<SotmSim.World> c = (Consumer<SotmSim.World>) row[1];
            double exitR = ShotSolver.EXIT_RADIUS;
            c.accept(w);
            SotmSim.Result vg = eval(SotmSim.Aim.VIRTUAL_GOAL, w, null), ph = eval(SotmSim.Aim.PHYSICS, w, null);
            ShotSolver.EXIT_RADIUS = exitR;
            System.out.printf(Locale.US, "%-30s VG hit %5.1f%% | PHYSICS %s%n", row[0], 100 * vg.hitRate(), ph.row());
        }
    }

    /** A perfect world (no noise, scatter, lag; true servos = model; true ball = nominal), then one error at a time. */
    static SotmSim.World perfect() {
        SotmSim.World w = new SotmSim.World();
        w.ball = new SotmSim.World().ball;
        w.ball.cd = SotmSim.NOMINAL.cd; w.ball.clMax = SotmSim.NOMINAL.clMax; w.eta = SotmSim.NOMINAL_ETA;
        w.cdScatter = w.clScatter = w.speedScatter = w.pitchScatter = w.yawScatter = 0;
        w.turretRate = Turret.SERVO_TYPE.speed; w.hoodServoRate = ShotSolver.HOOD_SERVO_RATE;
        w.servoDelay = 0; w.servoTau = 1e-4; w.wheelDip = 0; w.wheelNoise = 0;
        w.odomLag = 0; w.velNoise = 0; w.omegaNoise = 0; w.poseBias = 0; w.feedJitter = 0; w.writeFrac = 0;
        return w;
    }

    static void budget() {
        Object[][] rows = {
                {"perfect", (Consumer<SotmSim.World>) x -> {}},
                {"+ model mismatch (Cd/Cl/eta)", (Consumer<SotmSim.World>) x -> { SotmSim.World d = new SotmSim.World(); x.ball = d.ball; x.eta = d.eta; }},
                {"+ Cd/Cl scatter", (Consumer<SotmSim.World>) x -> { x.cdScatter = 0.05; x.clScatter = 0.03; }},
                {"+ speed/angle scatter", (Consumer<SotmSim.World>) x -> { x.speedScatter = 0.008; x.pitchScatter = x.yawScatter = Math.toRadians(0.3); }},
                {"+ servo lag & slow", (Consumer<SotmSim.World>) x -> { SotmSim.World d = new SotmSim.World(); x.turretRate = d.turretRate; x.hoodServoRate = d.hoodServoRate; x.servoDelay = d.servoDelay; x.servoTau = d.servoTau; }},
                {"+ wheel dip", (Consumer<SotmSim.World>) x -> x.wheelDip = 40},
                {"+ wheel noise", (Consumer<SotmSim.World>) x -> x.wheelNoise = 4},
                {"+ odometry lag", (Consumer<SotmSim.World>) x -> x.odomLag = 0.02},
                {"+ velocity noise", (Consumer<SotmSim.World>) x -> { x.velNoise = 3; x.omegaNoise = 0.04; }},
                {"+ pose bias", (Consumer<SotmSim.World>) x -> x.poseBias = 1},
                {"+ feed jitter", (Consumer<SotmSim.World>) x -> x.feedJitter = 0.012},
        };
        int n = SotmSim.scenarioCount();
        with(m("MAX_EXPECTED_MISS", 1e9), () -> {
            for (Object[] row : rows) {
                SotmSim.World w = perfect();
                @SuppressWarnings("unchecked") Consumer<SotmSim.World> c = (Consumer<SotmSim.World>) row[1];
                c.accept(w);
                StringBuilder sb = new StringBuilder(String.format(Locale.US, "%-30s", row[0]));
                for (SotmSim.Aim aim : new SotmSim.Aim[]{SotmSim.Aim.VIRTUAL_GOAL, SotmSim.Aim.PHYSICS}) {
                    SotmSim.Result[] per = new SotmSim.Result[n];
                    SotmSim.Result all = eval(aim, w, per);
                    sb.append(String.format(Locale.US, " | %s mean %5.2f still70 %5.2f strafe30 %5.2f strafe55 %5.2f hit %3.0f%%",
                            aim == SotmSim.Aim.PHYSICS ? "PH" : "VG", all.meanMiss(), per[1].meanMiss(), per[3].meanMiss(), per[4].meanMiss(), 100 * all.hitRate()));
                }
                System.out.println(sb);
            }
        });
    }

    static void design() {
        double saved = SotmSim.TABLE_LAUNCH_DEG;
        try {
            for (double deg : new double[]{60, 64, 68, 72, 75, 78}) {
                SotmSim.TABLE_LAUNCH_DEG = deg;
                SotmSim.centreHood();
                SotmSim.World w = new SotmSim.World();
                SotmSim.Result[] per = new SotmSim.Result[SotmSim.scenarioCount()];
                SotmSim.Result[] keep = new SotmSim.Result[1];
                with(m("MAX_EXPECTED_MISS", 1e9), () -> keep[0] = eval(SotmSim.Aim.PHYSICS, w, per));
                SotmSim.Result ph = keep[0];
                System.out.printf(Locale.US, "design %4.0f deg (hood %.0f..%.0f): PHYSICS %s | still70 %.2f strafe55 %.2f%n",
                        deg, Math.toDegrees(Shooter.minLaunchAngle()), Math.toDegrees(Shooter.maxLaunchAngle()), ph.row(),
                        per[1].meanMiss(), per[4].meanMiss());
            }
        } finally {
            SotmSim.TABLE_LAUNCH_DEG = saved;
            SotmSim.centreHood();
        }
    }
}
