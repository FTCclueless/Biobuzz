package org.firstinspires.ftc.teamcode.subsystems.shooter;

import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.Vector3;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Random;

/**
 * Closed-loop shoot-on-the-move simulator: the solver runs every loop against a "true" robot it only
 * sees through its sensors, the way it runs on the real one.
 *
 * Truth (2 ms steps): the robot follows a scripted field velocity; the turret and hood servos take
 * each command after a delay, with a first-order lag and a rate limit slower than the solver assumes;
 * the wheel closes on its target and dips when a ball goes through; a fed ball leaves FEED latency
 * (with jitter) later from wherever the turret, hood and robot really are, with its own drag, lift,
 * speed and angle scatter. The solver sees odometry that is late and noisy, a noisy wheel reading,
 * and the turret / hood as nPriorityServo models them (rate only). The table is the one a team would
 * measure standing still on the true robot.
 */
final class SotmSim {
    static final Vector3 TARGET = new Vector3(13.37, -12.75, 59.55);
    static final BallFlight.Ball NOMINAL = new BallFlight.Ball(2.8, 0.0243, 0.33, 0.5, 0.20);
    static final double NOMINAL_ETA = 0.50, NOMINAL_SPIN = BallFlight.SPIN_RATIO;
    /** The table's design launch angle; the hood's travel is centred on it. */
    static double TABLE_LAUNCH_DEG = 68;

    enum Aim { NONE, VIRTUAL_GOAL, PHYSICS }

    /** The true robot and ball. Defaults are a plausible mismatch from the solver's nominal model. */
    static final class World {
        BallFlight.Ball ball = new BallFlight.Ball(2.8, 0.0243, 0.38, 0.5, 0.17);
        double eta = 0.53;
        /** Truth the model has no terms for: exit efficiency curving with wheel speed (per in/s and per
         *  (in/s)^2 from 450) and changing with the hood (per deg from the design angle); the ball leaving
         *  off the hood's angle; its spin; and a wheel reading scaled off the true surface speed. */
        double etaSlope = 0, etaCurve = 0, etaPerDeg = 0, launchOffsetDeg = 0, spinRatio = BallFlight.SPIN_RATIO, wheelScale = 1;
        /** The solver's model of the ball and shooter: nominal until a calibration fits it. */
        BallFlight.Ball modelBall = new BallFlight.Ball(NOMINAL.diameterIn, NOMINAL.massKg, NOMINAL.cd, NOMINAL.clPerSpin, NOMINAL.clMax);
        double modelEta = NOMINAL_ETA, modelEtaPerWheel = 0, modelOffsetDeg = 0, modelEtaPerDeg = 0, modelSpin = NOMINAL_SPIN;

        double trueEta(double wheel, double pitch) {
            double dw = wheel - 450;
            return eta + etaSlope * dw + etaCurve * dw * dw + etaPerDeg * (Math.toDegrees(pitch) - TABLE_LAUNCH_DEG);
        }

        /** Puts the solver's model into BallFlight (the solver reads it from there). */
        void useModel() {
            BallFlight.EXIT_EFFICIENCY = modelEta;
            BallFlight.ETA_PER_WHEEL = modelEtaPerWheel;
            BallFlight.LAUNCH_OFFSET_DEG = modelOffsetDeg;
            BallFlight.ETA_PER_DEG = modelEtaPerDeg;
            BallFlight.SPIN_RATIO = modelSpin;
        }
        double cdScatter = 0.05, clScatter = 0.03, speedScatter = 0.008;
        double pitchScatter = Math.toRadians(0.3), yawScatter = Math.toRadians(0.3);
        double turretRate = 0.85 * Turret.SERVO_TYPE.speed, hoodServoRate = 0.9 * ShotSolver.HOOD_SERVO_RATE;
        double servoDelay = 0.015, servoTau = 0.02;
        double wheelTau = 0.07, wheelAccel = 1500, wheelDip = 40, wheelNoise = 4;
        double odomLag = 0.02, velNoise = 3, omegaNoise = 0.04, poseBias = 1.0;
        double feedLatency = 0.10, feedJitter = 0.012, firstBallExtra = 0.06, feedGap = 0.15;
        double loopMin = 0.015, loopMax = 0.025;
        /** When in its loop the robot's writes go out, as a share of the loop: Robot.update reads first, writes last. */
        double writeFrac = 0.8;
        double exitRadius = ShotSolver.EXIT_RADIUS;
        /** The up cell's opening: 20 in wide along field x, 14 in tall, the face tipped 30 deg back from vertical
         *  and facing (horizontally) openingFaceDeg: -90 = the red alliance wall. A make: the ball's centre comes
         *  down through it from the front, a ball radius inside every edge. */
        double openingW = 20, openingH = 14, openingTiltDeg = 30, openingFaceDeg = -90;
        int balls = 3;
        double timeout = 3.0;
    }

    interface Drive { void at(double t, double[] v); } // field vx, vy, omega at time t

    static final class Scenario {
        final String name;
        final Pose2d start;
        final Drive drive;
        final double trigger;

        Scenario(String name, Pose2d start, double trigger, Drive drive) {
            this.name = name;
            this.start = start;
            this.trigger = trigger;
            this.drive = drive;
        }
    }

    static final class Result {
        int runs, balls, fired, hits;
        final List<Double> misses = new ArrayList<>(), predicted = new ArrayList<>(); // predicted: the solver's expected miss when fed
        double sumFirst, sumAll;
        int nFirst, nAll;
        double sumSolve, maxSolve;
        long solves, steps;

        double hitRate() { return balls == 0 ? 0 : hits / (double) balls; }
        double firedRate() { return balls == 0 ? 0 : fired / (double) balls; }
        double accuracy() { return fired == 0 ? 0 : hits / (double) fired; }
        double meanMiss() { return misses.stream().mapToDouble(Double::doubleValue).average().orElse(Double.NaN); }
        double pMiss(double q) {
            double[] m = misses.stream().mapToDouble(Double::doubleValue).sorted().toArray();
            return m.length == 0 ? Double.NaN : m[(int) Math.min(m.length - 1, Math.floor(q * m.length))];
        }
        double meanFirst() { return nFirst == 0 ? Double.NaN : sumFirst / nFirst; }
        double meanAll() { return nAll == 0 ? Double.NaN : sumAll / nAll; }
        double meanSolveMs() { return solves == 0 ? 0 : sumSolve / solves; }
        double stepsPerSolve() { return solves == 0 ? 0 : steps / (double) solves; }

        void add(Result r) {
            runs += r.runs; balls += r.balls; fired += r.fired; hits += r.hits; misses.addAll(r.misses); predicted.addAll(r.predicted);
            sumFirst += r.sumFirst; nFirst += r.nFirst; sumAll += r.sumAll; nAll += r.nAll;
            sumSolve += r.sumSolve; maxSolve = Math.max(maxSolve, r.maxSolve); solves += r.solves; steps += r.steps;
        }

        String row() {
            return String.format(Locale.US, "hit %5.1f%%  acc %5.1f%%  fired %5.1f%%  miss %4.2f/%4.2f/%4.2f in  first %.2f s  all %.2f s",
                    100 * hitRate(), 100 * accuracy(), 100 * firedRate(), meanMiss(), pMiss(0.5), pMiss(0.9), meanFirst(), meanAll());
        }
    }

    // ---------------------------------------------------------------- the measured table

    /** A true ball's launch: BallFlight with the world's efficiency, offset and spin for this shot, then the model put back. */
    static void trueLaunch(World w, double[] s, double x, double y, double yaw, double pitch, double trueWheel,
                           double vx, double vy, BallFlight.Ball b) {
        double e = BallFlight.EXIT_EFFICIENCY, k = BallFlight.ETA_PER_WHEEL, o = BallFlight.LAUNCH_OFFSET_DEG, sp = BallFlight.SPIN_RATIO,
                pd = BallFlight.ETA_PER_DEG;
        BallFlight.EXIT_EFFICIENCY = w.trueEta(trueWheel, pitch);
        BallFlight.ETA_PER_WHEEL = 0;
        BallFlight.ETA_PER_DEG = 0;
        BallFlight.LAUNCH_OFFSET_DEG = w.launchOffsetDeg;
        BallFlight.SPIN_RATIO = w.spinRatio;
        try {
            BallFlight.launch(s, x, y, ShotSolver.EXIT_HEIGHT, yaw, pitch, trueWheel, vx, vy, b);
        } finally {
            BallFlight.EXIT_EFFICIENCY = e; BallFlight.ETA_PER_WHEEL = k; BallFlight.LAUNCH_OFFSET_DEG = o; BallFlight.SPIN_RATIO = sp;
            BallFlight.ETA_PER_DEG = pd;
        }
    }

    private static final double[] S = new double[BallFlight.N], OUT = new double[3];

    /** True standing carry to the cell's height at a wheel READING (what the robot sees), NaN if it never gets up there. */
    static double trueCarry(World w, double pitch, double wheelRead, BallFlight.Ball b) {
        trueLaunch(w, S, 0, 0, 0, pitch, wheelRead / w.wheelScale, 0, 0, b);
        return BallFlight.crossDescending(S, TARGET.z, b, OUT) ? OUT[0] : Double.NaN;
    }

    /** The dense table a team would measure standing still on the true robot: every 5 in, 9 speeds a row. */
    static ShotTable2 measureTable(World w) {
        return ShotCalibration.buildTable((p, wr) -> trueCarry(w, p, wr, w.ball), Math.toRadians(TABLE_LAUNCH_DEG), d -> d - w.exitRadius);
    }

    /** The same table measured the way a team does: each row's speed tuned by eye until the mean of `balls`
     *  scattered shots looks centred, so each row is off by what that mean got wrong. */
    static ShotTable2 measureTableNoisy(World w, Random rng, int balls) {
        double design = Math.toRadians(TABLE_LAUNCH_DEG);
        return ShotCalibration.buildTable((p, wr) -> trueCarry(w, p, wr, w.ball), design, d -> {
            double flight = d - w.exitRadius, a = 100, b = 1500;
            for (int i = 0; i < 40; i++) {
                double mid = (a + b) / 2, c = trueCarry(w, design, mid, w.ball);
                if (Double.isNaN(c) || c < flight) a = mid; else b = mid;
            }
            double read = (a + b) / 2, sum = 0;
            int n = 0;
            for (int k = 0; k < balls; k++) {
                BallFlight.Ball bb = scattered(w, rng);
                trueLaunch(w, S, 0, 0, 0, design + w.pitchScatter * rng.nextGaussian(),
                        (read + w.wheelNoise * rng.nextGaussian()) / w.wheelScale * (1 + w.speedScatter * rng.nextGaussian()), 0, 0, bb);
                if (!BallFlight.crossDescending(S, TARGET.z, bb, OUT)) continue;
                sum += OUT[0] - flight + CAL_READ_SIGMA * rng.nextGaussian();
                n++;
            }
            return flight - (n == 0 ? 0 : sum / n); // they saw it land long by the mean, so they tuned it that much short
        });
    }

    /** Steepest row design: the hood's margin short of its limit. */

    /** The table built from the world's (calibrated or nominal) model instead of measured. */
    static ShotTable2 modelTable(World w) {
        w.useModel();
        return ShotCalibration.modelTable(w.modelBall, ShotSolver.EXIT_HEIGHT, TARGET.z, Math.toRadians(TABLE_LAUNCH_DEG), w.exitRadius);
    }

    static double STANDING_FROM = 42;

    /** Noise-free check of a table plus the world's model, through the solver: standing at 6 in steps from
     *  STANDING_FROM to 150 in (off the rows), with the wheel at the table's hold speed and 20 in/s either
     *  side (the hood compensating), the solver's answer flown on the true robot. {rms, worst} along-range
     *  miss (in) of the shots it would fire (never reaching the rim counts 30), and the share it refused. */
    static double[] standingError(World w, ShotTable2 t) {
        double ss = 0, worst = 0;
        int n = 0, refused = 0;
        Pose2d still = new Pose2d(0, 0, 0);
        for (double d = STANDING_FROM; d <= 150; d += 6) {
            Pose2d p = around(d, 220, -60);
            double c = Math.cos(p.heading), sn = Math.sin(p.heading);
            double ex = p.x + ShotSolver.TURRET_OFFSET_X * c - ShotSolver.TURRET_OFFSET_Y * sn;
            double ey = p.y + ShotSolver.TURRET_OFFSET_X * sn + ShotSolver.TURRET_OFFSET_Y * c;
            double flight = Math.hypot(TARGET.x - ex, TARGET.y - ey) - w.exitRadius;
            double hold = t.getFlywheelForDistance(flight + w.exitRadius);
            for (double dw = -20; dw <= 20; dw += 20) {
                ShotSolver solver = new ShotSolver();
                w.useModel();
                ShotSolver.Shot shot = null;
                double turret = 0;
                for (int i = 0; i < 4; i++) {
                    shot = solver.solve(ShotSolver.Method.PHYSICS, p, still, 0.02, hold + dw, turret, Double.NaN, TARGET, t, w.modelBall);
                    turret = shot.turretAngle;
                }
                double carried = trueCarry(w, shot.launchAngle, hold + dw, w.ball);
                double e = Double.isNaN(carried) ? 30 : Math.min(30, Math.abs(carried - flight));
                if (!shot.ready) { refused++; continue; }
                if (DEBUG) System.out.printf(Locale.US, "  d %5.1f wheel %4.0f%+4.0f -> %-26s launch %5.1f hood %5.1f..%5.1f miss %5.1f %s%n", flight + w.exitRadius,
                        hold, dw, shot.method, Math.toDegrees(shot.launchAngle), Math.toDegrees(Shooter.minLaunchAngle()),
                        Math.toDegrees(Shooter.maxLaunchAngle()), Double.isNaN(carried) ? Double.NaN : carried - flight, shot.note);
                ss += e * e;
                worst = Math.max(worst, e);
                n++;
            }
        }
        BallFlight.EXIT_EFFICIENCY = NOMINAL_ETA; BallFlight.ETA_PER_WHEEL = 0; BallFlight.LAUNCH_OFFSET_DEG = 0;
        BallFlight.ETA_PER_DEG = 0; BallFlight.SPIN_RATIO = NOMINAL_SPIN;
        return new double[]{Math.sqrt(ss / Math.max(1, n)), worst, refused / (double) (n + refused)};
    }

    // ---------------------------------------------------------------- calibration

    /** Calibration session: standing at these distances, both hood ends; reading error of the offset (in). */
    static double[] CAL_DISTANCES = {45, 70, 95, 120, 145};
    /** Hood settings shot at each distance, as a fraction of its travel (3 deg in from each end). */
    static double[] CAL_HOOD = {0, 0.5, 1};
    /** Balls per setting (a standing burst), and false for a noise-free session (the model-structure floor). */
    static int CAL_BALLS = 2;
    static boolean CAL_NOISY = true;
    static double CAL_READ_SIGMA = 1.0;

    /**
     * What the team does: at each distance and both ends of the hood (3 deg in), set the hood and the
     * speed the current model says hits, shoot one ball, and write down how long or short it came down.
     * Then fit the model to those shots (into w.model*). Returns the fit's rms residual (in).
     */
    static double calibrate(World w, Random rng) { return calibrate(w, rng, new ShotCalibration()); }

    /** The same, filling cal with the session's shots (what the robot's ShotLog would hold). */
    static double calibrate(World w, Random rng, ShotCalibration cal) {
        w.useModel();
        double lo = Shooter.minLaunchAngle() + Math.toRadians(3), hi = Shooter.maxLaunchAngle() - Math.toRadians(3);
        for (double d : CAL_DISTANCES) {
            for (double f : CAL_HOOD) {
                double pitch = lo + f * (hi - lo);
                double flight = d - w.exitRadius, wLo = 100, wHi = 1500; // model speed that carries the flight
                for (int i = 0; i < 40; i++) {
                    double mid = (wLo + wHi) / 2, c = ShotCalibration.carry(pitch, mid, w.modelBall, ShotSolver.EXIT_HEIGHT, TARGET.z);
                    if (Double.isNaN(c) || c < flight) wLo = mid; else wHi = mid;
                }
                double z = CAL_NOISY ? 1 : 0;
                for (int ball = 0; ball < CAL_BALLS; ball++) {
                    double read = (wLo + wHi) / 2 + z * w.wheelNoise * rng.nextGaussian();
                    BallFlight.Ball b = CAL_NOISY ? scattered(w, rng) : w.ball;
                    double truePitch = pitch + z * w.pitchScatter * rng.nextGaussian();
                    trueLaunch(w, S, 0, 0, 0, truePitch, read / w.wheelScale * (1 + z * w.speedScatter * rng.nextGaussian()), 0, 0, b);
                    if (!BallFlight.crossDescending(S, TARGET.z, b, OUT)) continue; // way short: nothing to read
                    cal.add(d, read, pitch, OUT[0] - flight + z * CAL_READ_SIGMA * rng.nextGaussian());
                }
            }
        }
        double rms = cal.fit(w.modelBall, ShotSolver.EXIT_HEIGHT, TARGET.z);
        w.modelEta = BallFlight.EXIT_EFFICIENCY;
        w.modelEtaPerWheel = BallFlight.ETA_PER_WHEEL;
        w.modelOffsetDeg = BallFlight.LAUNCH_OFFSET_DEG;
        w.modelEtaPerDeg = BallFlight.ETA_PER_DEG;
        w.modelSpin = BallFlight.SPIN_RATIO;
        return rms;
    }

    static BallFlight.Ball scattered(World w, Random rng) {
        return new BallFlight.Ball(w.ball.diameterIn, w.ball.massKg, Math.max(0.1, w.ball.cd + w.cdScatter * rng.nextGaussian()),
                w.ball.clPerSpin, Math.max(0, w.ball.clMax + w.clScatter * rng.nextGaussian()));
    }

    /** A plausible robot nobody has measured: every truth parameter drawn from its spread. */
    static World randomWorld(long seed) {
        Random r = new Random(seed * 7919 + 13);
        World w = new World();
        w.eta = 0.42 + 0.2 * r.nextDouble();
        w.etaSlope = 1.5e-4 * r.nextGaussian();
        w.etaCurve = 3e-7 * r.nextGaussian();
        w.etaPerDeg = 0.002 * r.nextGaussian();
        w.launchOffsetDeg = 2 * r.nextGaussian();
        w.spinRatio = 0.4 + 0.6 * r.nextDouble();
        w.wheelScale = 1 + 0.02 * r.nextGaussian();
        w.ball.cd = 0.28 + 0.17 * r.nextDouble();
        w.ball.clMax = 0.12 + 0.14 * r.nextDouble();
        return w;
    }

    /** Noise nobody has measured either: odometry, wheel, loop, feed and shot scatter each drawn around the defaults
     *  the solver constants were tuned on, so a tuner has something to adapt to. */
    static World randomNoise(World w, long seed) {
        Random r = new Random(seed * 0x9E3779B97F4A7C15L); // spread: nearby seeds give near-equal first draws
        w.velNoise = 1 + 4 * r.nextDouble();
        w.omegaNoise = 0.02 + 0.06 * r.nextDouble();
        w.wheelNoise = 2 + 6 * r.nextDouble();
        w.odomLag = 0.005 + 0.035 * r.nextDouble();
        w.feedLatency = 0.06 + 0.10 * r.nextDouble();
        w.feedJitter = 0.005 + 0.02 * r.nextDouble();
        w.loopMin = 0.010 + 0.010 * r.nextDouble();
        w.loopMax = w.loopMin + 0.005 + 0.015 * r.nextDouble();
        double k = 0.5 + r.nextDouble();
        w.cdScatter *= k; w.clScatter *= k; w.speedScatter *= k; w.pitchScatter *= k; w.yawScatter *= k;
        w.writeFrac = 0.6 + 0.4 * r.nextDouble(); // drawn last: the draws above keep their values
        return w;
    }

    // ---------------------------------------------------------------- truth models

    /** A servo that takes each command after a delay, lags it, and is rate limited. */
    static final class TrueServo {
        double pos, rate, tau, delay;
        private final double[] ct = new double[256], cv = new double[256];
        private int n;

        TrueServo(double pos, double rate, double tau, double delay) {
            this.pos = pos; this.rate = rate; this.tau = tau; this.delay = delay;
            command(-1, pos);
        }

        void command(double t, double v) {
            if (n == ct.length) { System.arraycopy(ct, 128, ct, 0, 128); System.arraycopy(cv, 128, cv, 0, 128); n = 128; }
            ct[n] = t; cv[n] = v; n++;
        }

        void step(double t, double h) {
            double target = cv[0];
            for (int i = n - 1; i >= 0; i--) if (ct[i] <= t - delay) { target = cv[i]; break; }
            double d = (target - pos) * (1 - Math.exp(-h / tau));
            pos += Math.max(-rate * h, Math.min(rate * h, d));
        }
    }

    /** nPriorityServo's own estimate: moves to the latest command at the modelled rate, no lag. */
    static double servoEstimate(double est, double cmd, double rate, double dt) {
        double d = cmd - est;
        return Math.abs(d) <= rate * dt ? cmd : est + Math.signum(d) * rate * dt;
    }

    // ---------------------------------------------------------------- one run

    static final double H = 0.002;
    static boolean DEBUG = false;
    static double DEBUG_WINDOW = 0.3;

    static Result run(Aim aim, World w, Scenario sc, ShotTable2 table, long seed) {
        Random rng = new Random(seed);
        Result r = new Result();
        r.runs = 1;
        r.balls = w.balls;
        ShotSolver solver = new ShotSolver();
        double savedEta = BallFlight.EXIT_EFFICIENCY, savedK = BallFlight.ETA_PER_WHEEL, savedO = BallFlight.LAUNCH_OFFSET_DEG,
                savedD = BallFlight.ETA_PER_DEG;
        w.useModel();

        // truth state
        double x = sc.start.x, y = sc.start.y, hd = sc.start.heading;
        double[] v = new double[3];
        double bearing0 = Math.atan2(TARGET.y - y, TARGET.x - x);
        double turret0 = Turret.chooseReachable(Turret.fromFieldBearing(bearing0, hd), 0);
        double d0 = Math.hypot(TARGET.x - x, TARGET.y - y);
        double wheelHold = table.getFlywheelForDistance(d0);
        double hood0 = table.getLaunchAngleForDistanceAndFlywheel(d0, wheelHold);
        TrueServo turret = new TrueServo(turret0, w.turretRate, w.servoTau, w.servoDelay);
        double hoodToServo = Shooter.hoodGearRatio;
        TrueServo hood = new TrueServo((hood0 - Shooter.minLaunchAngle()) * hoodToServo, w.hoodServoRate, w.servoTau, w.servoDelay);
        double wheel = wheelHold / w.wheelScale, wheelCmd = wheelHold; // true speed; the table is in readings
        double wheelNext = wheelHold, wheelAt = 0; // the wheel command written at the end of the loop

        // what the robot believes
        double turretEst = turret0, hoodEst = hood.pos, turretCmd = turret0;
        double tRateF = 0, lastTarget = turret0;
        double biasX = w.poseBias * rng.nextGaussian(), biasY = w.poseBias * rng.nextGaussian();

        // odometry history at H resolution
        int maxSteps = (int) ((sc.trigger + w.timeout + 1) / H) + 10;
        double[][] hist = new double[maxSteps][6];
        int histN = 0;

        double t = 0, nextLoop = 0, feedFree = 0;
        int left = w.balls, pendingN = 0;
        double[] pending = new double[w.balls], pendingEm = new double[w.balls];
        double em = Double.NaN;
        double lastRelease = Double.NaN, firstRelease = Double.NaN;
        boolean first = true;
        double end = sc.trigger + w.timeout;
        double lastLoop = -1;

        while (t < end) {
            // ---- the robot loop
            if (t >= nextLoop) {
                double dt = lastLoop < 0 ? 0 : t - lastLoop;
                lastLoop = t;
                nextLoop = t + w.loopMin + (w.loopMax - w.loopMin) * rng.nextDouble();
                double tw = t + w.writeFrac * (nextLoop - t); // read at t, written tw: commands act from then
                int k = Math.max(0, Math.min(histN - 1, (int) Math.round((t - w.odomLag) / H)));
                double[] o = histN == 0 ? new double[]{x, y, hd, 0, 0, 0} : hist[k];
                Pose2d pose = new Pose2d(o[0] + biasX, o[1] + biasY, o[2]);
                Pose2d vel = new Pose2d(o[3] + w.velNoise * rng.nextGaussian(), o[4] + w.velNoise * rng.nextGaussian(),
                        o[5] + w.omegaNoise * rng.nextGaussian());
                double wheelRead = wheel * w.wheelScale + w.wheelNoise * rng.nextGaussian();
                double hoodLaunchEst = Shooter.minLaunchAngle() + hoodEst / hoodToServo;

                double aimTurret, aimLaunch, aimWheel;
                boolean ready;
                if (aim == Aim.NONE) {
                    double b = Math.atan2(TARGET.y - pose.y, TARGET.x - pose.x), d = Math.hypot(TARGET.x - pose.x, TARGET.y - pose.y);
                    aimTurret = Turret.fromFieldBearing(b, pose.heading);
                    aimWheel = table.getFlywheelForDistance(d);
                    aimLaunch = table.getLaunchAngleForDistanceAndFlywheel(d, wheelRead);
                    ready = first ? Math.abs(Turret.chooseReachable(aimTurret, turretEst) - turretEst) <= Turret.IN_POSITION_TOLERANCE
                            && Math.abs(wheelRead - aimWheel) < Flywheel.AT_VEL_THRESH : true;
                } else {
                    long st0 = BallFlight.steps;
                    ShotSolver.Shot shot = solver.solve(aim == Aim.PHYSICS ? ShotSolver.Method.PHYSICS : ShotSolver.Method.VIRTUAL_GOAL,
                            pose, vel, dt, wheelRead, turretEst, hoodLaunchEst, TARGET, table, w.modelBall);
                    r.steps += BallFlight.steps - st0;
                    r.solves++;
                    r.sumSolve += shot.solveMs;
                    r.maxSolve = Math.max(r.maxSolve, shot.solveMs);
                    aimTurret = shot.turretAngle;
                    aimLaunch = shot.launchAngle;
                    aimWheel = shot.wheelTarget;
                    ready = shot.ready;
                    em = shot.expectedMiss;
                    if (DEBUG && t >= sc.trigger && t < sc.trigger + DEBUG_WINDOW)
                        System.out.printf(Locale.US, "  t %.3f %s ready %b travel %.3f em %.2f launch %.1f hoodEst %.1f wheel %.0f->%.0f rel %.0f k %.4f | %s%n",
                                t, shot.method, shot.ready, shot.travel, shot.expectedMiss, Math.toDegrees(shot.launchAngle),
                                Math.toDegrees(hoodLaunchEst), wheelRead, shot.wheelTarget, shot.wheelAtRelease, shot.speedScale, shot.note);
                }
                // Turret.setTargetAngle + update: reachable target, then its own one-loop lead.
                double target = Turret.chooseReachable(aimTurret, turretEst);
                if (dt > 0) {
                    double raw = (target - lastTarget) / dt;
                    tRateF = tRateF * (1 - Turret.TARGET_RATE_FILTER) + raw * Turret.TARGET_RATE_FILTER;
                    tRateF = Math.max(-Turret.MAX_TARGET_RATE, Math.min(Turret.MAX_TARGET_RATE, tRateF));
                }
                lastTarget = target;
                turretCmd = Math.max(Turret.lowLimit(), Math.min(Turret.highLimit(), target + tRateF * Math.max(dt, 0.02) * Turret.LEAD_LOOPS));
                turret.command(tw, turretCmd);
                double hoodCmd = Shooter.hoodAngleForLaunch(Double.isNaN(aimLaunch) ? hood0 : aimLaunch);
                hood.command(tw, hoodCmd);
                if (t >= wheelAt) wheelCmd = wheelNext; // due by now: a write near the loop's end lands as this loop starts
                if (aimWheel > 0) { wheelNext = aimWheel; wheelAt = tw; }
                if (dt > 0) {
                    turretEst = servoEstimate(turretEst, turretCmd, Turret.SERVO_TYPE.speed, dt);
                    hoodEst = servoEstimate(hoodEst, hoodCmd, ShotSolver.HOOD_SERVO_RATE, dt);
                }

                if (t >= sc.trigger && left > 0 && t >= feedFree && ready) {
                    double rel = tw + w.feedLatency + w.feedJitter * rng.nextGaussian() + (first ? w.firstBallExtra : 0);
                    pendingEm[pendingN] = em;
                    pending[pendingN++] = rel;
                    feedFree = rel + w.feedGap;
                    left--;
                    first = false;
                }
            }

            // ---- truth, one H step
            sc.drive.at(t + H / 2, v);
            double turretBefore = turret.pos;
            if (t >= wheelAt) wheelCmd = wheelNext;
            x += v[0] * H;
            y += v[1] * H;
            hd += v[2] * H;
            turret.step(t, H);
            hood.step(t, H);
            double dw = (wheelCmd / w.wheelScale - wheel) * (1 - Math.exp(-H / w.wheelTau)); // it holds the READING at the target
            wheel += Math.max(-w.wheelAccel * H, Math.min(w.wheelAccel * H, dw));
            t += H;
            if (histN < maxSteps) {
                double[] hh = hist[histN++];
                hh[0] = x; hh[1] = y; hh[2] = hd; hh[3] = v[0]; hh[4] = v[1]; hh[5] = v[2];
            }

            for (int i = 0; i < pendingN; i++) {
                if (pending[i] > t) continue;
                double turretRate = (turret.pos - turretBefore) / H;
                double miss = release(w, rng, x, y, hd, v, turret.pos, turretRate, hood.pos, wheel);
                if (DEBUG) System.out.printf(Locale.US, "  RELEASE t %.3f wheel %.0f launch %.2f turret %.2f (cmd %.2f est %.2f) miss %.2f%n",
                        t, wheel, Math.toDegrees(Shooter.minLaunchAngle() + hood.pos / Shooter.hoodGearRatio),
                        Math.toDegrees(turret.pos), Math.toDegrees(turretCmd), Math.toDegrees(turretEst), miss);
                r.fired++;
                r.misses.add(miss);
                r.predicted.add(pendingEm[i]);
                if (lastMade) r.hits++;
                wheel -= w.wheelDip;
                if (Double.isNaN(firstRelease)) firstRelease = t;
                lastRelease = t;
                pendingEm[i] = pendingEm[pendingN - 1];
                pending[i] = pending[--pendingN];
                i--;
            }
            if (left == 0 && pendingN == 0) break;
        }
        BallFlight.EXIT_EFFICIENCY = savedEta;
        BallFlight.ETA_PER_WHEEL = savedK;
        BallFlight.LAUNCH_OFFSET_DEG = savedO;
        BallFlight.ETA_PER_DEG = savedD;
        BallFlight.SPIN_RATIO = NOMINAL_SPIN;
        if (!Double.isNaN(firstRelease)) { r.sumFirst = firstRelease - sc.trigger; r.nFirst = 1; }
        if (r.fired == w.balls) { r.sumAll = lastRelease - sc.trigger; r.nAll = 1; }
        return r;
    }

    /** One true ball from the true robot state; returns its miss at the cell's height (99 if it never gets there). */
    private static double release(World w, Random rng, double x, double y, double hd, double[] v,
                                  double turretAngle, double turretRate, double hoodServo, double wheel) {
        BallFlight.Ball b = scattered(w, rng);
        double c = Math.cos(hd), sn = Math.sin(hd);
        double ox = ShotSolver.TURRET_OFFSET_X * c - ShotSolver.TURRET_OFFSET_Y * sn;
        double oy = ShotSolver.TURRET_OFFSET_X * sn + ShotSolver.TURRET_OFFSET_Y * c;
        double yaw = hd - turretAngle + w.yawScatter * rng.nextGaussian(); // Turret: angle = heading - bearing
        double yawRate = v[2] - turretRate;
        double pitch = Shooter.minLaunchAngle() + hoodServo / Shooter.hoodGearRatio + w.pitchScatter * rng.nextGaussian();
        double speed = wheel * (1 + w.speedScatter * rng.nextGaussian());
        double cy = Math.cos(yaw), sy = Math.sin(yaw);
        double[] s = new double[BallFlight.N], out = new double[3];
        trueLaunch(w, s, x + ox + w.exitRadius * cy, y + oy + w.exitRadius * sy, yaw, pitch, speed,
                v[0] - v[2] * oy - yawRate * w.exitRadius * sy, v[1] + v[2] * ox + yawRate * w.exitRadius * cy, b);
        lastMade = throughOpening(w, s.clone(), b);
        if (!BallFlight.crossDescending(s, TARGET.z, b, out)) return 99;
        return Math.hypot(out[0] - TARGET.x, out[1] - TARGET.y);
    }

    /** Whether the last release() went in (the sim is single-threaded: BallFlight's scratch arrays are shared too). */
    static boolean lastMade;

    /** Flies s on through the opening's plane: in if it crosses from the front inside the opening, shrunk by the
     *  ball's radius. Rising back through the plane inside it (from under the cell) is not a make. */
    static boolean throughOpening(World w, double[] s, BallFlight.Ball b) {
        double f = Math.toRadians(w.openingFaceDeg), tl = Math.toRadians(w.openingTiltDeg);
        double nx = Math.cos(f) * Math.cos(tl), ny = Math.sin(f) * Math.cos(tl), nz = Math.sin(tl); // out of the face
        double ux = -Math.sin(f), uy = Math.cos(f);                                                 // along the width
        double vx = -Math.cos(f) * nz, vy = -Math.sin(f) * nz, vz = Math.cos(tl);                    // up the face
        double hu = w.openingW / 2 - b.diameterIn / 2, hv = w.openingH / 2 - b.diameterIn / 2;
        double px = 0, py = 0, pz = 0, prev = Double.NaN;
        for (double t = 0; t < BallFlight.MAX_FLIGHT_S && s[2] > 0; t += BallFlight.DT) {
            double dx = s[0] - TARGET.x, dy = s[1] - TARGET.y, dz = s[2] - TARGET.z;
            double side = dx * nx + dy * ny + dz * nz;
            if (!Double.isNaN(prev) && (prev > 0) != (side > 0)) {
                double k = prev / (prev - side);
                double qx = px + k * (dx - px), qy = py + k * (dy - py), qz = pz + k * (dz - pz);
                boolean inside = Math.abs(qx * ux + qy * uy) <= hu && Math.abs(qx * vx + qy * vy + qz * vz) <= hv;
                if (prev > 0) return inside; // came down through the plane: in, or past the cell
                if (inside) return false;
            }
            prev = side; px = dx; py = dy; pz = dz;
            BallFlight.step(s, b, BallFlight.DT);
        }
        return false;
    }

    // ---------------------------------------------------------------- scenarios

    /** Start d inches from the cell at bearing-from-cell angle a (deg), facing so the turret points
     *  turretDeg (robot-relative, inside its -175..55 window) at the cell, as a driver would. */
    static Pose2d around(double d, double aDeg, double turretDeg) {
        double a = Math.toRadians(aDeg);
        double x = TARGET.x + d * Math.cos(a), y = TARGET.y + d * Math.sin(a);
        double bearing = Math.atan2(TARGET.y - y, TARGET.x - x);
        return new Pose2d(x, y, bearing + Math.toRadians(turretDeg)); // Turret: angle = heading - bearing
    }

    private static double turretDeg(Random rng) { return -60 + 70 * (rng.nextDouble() - 0.5); }

    /** Unit vectors at the start: radial (away from the cell) and tangential. */
    static double[] axes(Pose2d p) {
        double rx = p.x - TARGET.x, ry = p.y - TARGET.y, l = Math.hypot(rx, ry);
        return new double[]{rx / l, ry / l, -ry / l, rx / l};
    }

    static List<Scenario> scenarios(long seed) {
        List<Scenario> list = new ArrayList<>();
        Random rng = new Random(seed);
        for (double d : new double[]{45, 70, 95}) {
            Pose2d p = around(d, 200 + rng.nextDouble() * 40, turretDeg(rng));
            list.add(new Scenario("still " + (int) d, p, 0.0, (t, v) -> { v[0] = v[1] = v[2] = 0; }));
        }
        for (double sp : new double[]{30, 55}) {
            Pose2d p = around(70, 215 + rng.nextDouble() * 20, turretDeg(rng));
            double[] a = axes(p);
            list.add(new Scenario("strafe " + (int) sp, p, 0.4, (t, v) -> { v[0] = sp * a[2]; v[1] = sp * a[3]; v[2] = 0; }));
        }
        {
            Pose2d p = around(95, 220, turretDeg(rng));
            double[] a = axes(p);
            list.add(new Scenario("toward 40", p, 0.4, (t, v) -> { v[0] = -40 * a[0]; v[1] = -40 * a[1]; v[2] = 0; }));
            Pose2d q = around(45, 220, turretDeg(rng));
            double[] b = axes(q);
            list.add(new Scenario("away 40", q, 0.4, (t, v) -> { v[0] = 40 * b[0]; v[1] = 40 * b[1]; v[2] = 0; }));
        }
        {
            Pose2d p = around(65, 210, turretDeg(rng));
            double[] a = axes(p);
            list.add(new Scenario("accelerating 0->60", p, 0.0, (t, v) -> {
                double sp = Math.min(60, 150 * t);
                v[0] = sp * a[2]; v[1] = sp * a[3]; v[2] = 0;
            }));
            list.add(new Scenario("braking 60->0", p, 0.25, (t, v) -> {
                double sp = Math.max(0, 60 - 150 * Math.max(0, t - 0.2));
                v[0] = sp * a[2]; v[1] = sp * a[3]; v[2] = 0;
            }));
        }
        {
            double rad = 70, sp = 40, w0 = sp / rad, a0 = Math.toRadians(220);
            list.add(new Scenario("orbit 40, turning 1.2", around(rad, 220, turretDeg(rng)), 0.4, (t, v) -> {
                double a = a0 + w0 * t;
                v[0] = -sp * Math.sin(a); v[1] = sp * Math.cos(a); v[2] = 1.2; // turret sweeps ~0.6 rad/s
            }));
        }
        {
            Pose2d p = around(70, 225, turretDeg(rng));
            double[] a = axes(p);
            list.add(new Scenario("juke +/-40 at 0.8 Hz", p, 0.3, (t, v) -> {
                double sp = 40 * Math.sin(2 * Math.PI * 0.8 * t);
                v[0] = sp * a[2]; v[1] = sp * a[3]; v[2] = 0;
            }));
        }
        {
            // Driver-like: smooth random velocity (sum of sinusoids, ~35 in/s rms) and turning.
            Pose2d p = around(70, 215, turretDeg(rng));
            double[] f = new double[12];
            for (int i = 0; i < f.length; i++) f[i] = rng.nextDouble() * 2 * Math.PI;
            list.add(new Scenario("driver random", p, 0.4, (t, v) -> {
                v[0] = 25 * Math.sin(1.7 * t + f[0]) + 15 * Math.sin(3.9 * t + f[1]) + 8 * Math.sin(7.1 * t + f[2]);
                v[1] = 25 * Math.sin(1.3 * t + f[3]) + 15 * Math.sin(4.3 * t + f[4]) + 8 * Math.sin(6.7 * t + f[5]);
                v[2] = 0.7 * Math.sin(1.1 * t + f[6]) + 0.4 * Math.sin(2.9 * t + f[7]);
            }));
        }
        return list;
    }

    /** Every scenario over seeds 0..n-1, scenario layouts re-drawn per seed. */
    /** Shifts suite()'s seeds: a check on scenarios and noise a search never saw. */
    static int SEED_OFFSET = 0;

    static Result suite(Aim aim, World w, ShotTable2 table, int n, Result[] perScenario) {
        Result all = new Result();
        for (int sd = SEED_OFFSET; sd < SEED_OFFSET + n; sd++) {
            List<Scenario> list = scenarios(1000 + sd);
            for (int i = 0; i < list.size(); i++) {
                Result r = run(aim, w, list.get(i), table, 31L * sd + i);
                all.add(r);
                if (perScenario != null) {
                    if (perScenario[i] == null) perScenario[i] = new Result();
                    perScenario[i].add(r);
                }
            }
        }
        return all;
    }

    static int scenarioCount() { return scenarios(0).size(); }
    static String scenarioName(int i) { return scenarios(0).get(i).name; }

    /** The real hood: 192:35 gearing gives 16.7 deg of launch angle over HOOD_MAX. Pinned so dashboard tuning
     *  of Shooter.hoodGearRatio / hoodSweep can't change what the sim models. */
    static final double HOOD_GEAR_RATIO = 192.0 / 35.0;

    /** Hood centred on the table's design angle, with the real hood's travel. Returns what to restore. */
    static double[] centreHood() {
        double[] saved = {Shooter.hoodSweep, Shooter.hoodGearRatio};
        Shooter.hoodGearRatio = HOOD_GEAR_RATIO;
        Shooter.hoodSweep = Math.toRadians(TABLE_LAUNCH_DEG) - Shooter.HOOD_MAX / Shooter.hoodGearRatio / 2;
        return saved;
    }

    static void restoreHood(double[] saved) { Shooter.hoodSweep = saved[0]; Shooter.hoodGearRatio = saved[1]; }

    static String fmt(double[] a) { return Arrays.toString(a); }
}
