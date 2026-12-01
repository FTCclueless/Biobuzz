package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.Vector3;
import org.firstinspires.ftc.teamcode.utils.priority.nPriorityServo;

/**
 * Shoot-on-the-move aim: turret angle, launch (hood) angle and wheel target for a moving robot, plus
 * whether to fire now.
 *
 * Timing. The aim is re-solved every loop, so the command sent now only has to be right when the
 * mechanisms get there: AIM_LEAD_S (servo write + response) plus whatever turret / hood travel is
 * left. That is the horizon the robot is predicted over. Firing is a separate question: a ball fed
 * now leaves FEED_LATENCY_S later, and by then the turret and hood must have arrived, so the shot is
 * only ready once their remaining travel is within FIRE_LEAD_S.
 *
 * Robot motion. An alpha-beta tracker turns the odometry velocity into velocity + acceleration with
 * little lag; the pose is pushed forward by ODOMETRY_LATENCY_S plus the horizon, with the predicted
 * speed capped at what the drivetrain can do. The ball leaves from the turret's exit point
 * (TURRET_OFFSET + EXIT_RADIUS along the aim) and inherits that point's velocity: the robot's, its
 * rotation's (omega x r) and the turret's own swing (aim yaw rate x EXIT_RADIUS).
 *
 * Wheel. The wheel can't follow the motion, so the hood does the compensating: the hood is aimed for
 * the wheel speed predicted at release (filtered reading moving toward its target with WHEEL_TAU_S,
 * at most WHEEL_MAX_ACCEL), and the wheel target stays the stationary shot's speed unless the hood
 * would run out of travel.
 *
 * VIRTUAL_GOAL: aim the stationary table at target - v_exit * t, with t the flight time over the
 *   virtual distance, iterated to a fixed point.
 * PHYSICS: root-solve the ball-flight model for the yaw and launch angle that bring the ball down
 *   through the target at the predicted wheel speed, inside the hood's travel. With PHYSICS_USE_TABLE
 *   the model is first anchored to the measured table (one ball-speed scale fitted so the model lands
 *   the table's stationary shot from the virtual distance), which soaks up a mis-set Cd / efficiency.
 *   It then estimates the miss it can't control (wheel speed, shot-to-shot drag scatter, velocity and
 *   timing error) from the shot's own sensitivities and holds fire while that is above MAX_EXPECTED_MISS.
 */
@Config
public class ShotSolver {
    public enum Method { VIRTUAL_GOAL, PHYSICS }

    // --- Geometry: measure these. ---
    /** Height the ball leaves the shooter, in above the tiles. */
    public static double EXIT_HEIGHT = 16;
    /** Turret axis from the robot centre, robot frame: +x forward, +y left (in). */
    public static double TURRET_OFFSET_X = 0, TURRET_OFFSET_Y = 0;
    /** Horizontal distance from the turret axis to where the ball leaves the hood (in). */
    public static double EXIT_RADIUS = 0;

    // --- Timing. ---
    /** From a command to the turret / hood being there: the servo write plus its response. The aim is for now + this. */
    public static double AIM_LEAD_S = 0.0; // SotmBench search: the odometry latency below already covers it
    /** From the feed starting to the ball leaving the wheel. */
    public static double FEED_LATENCY_S = 0.10;
    /** Ready to feed once the turret and hood have at most this much travel (s) left: they finish while the ball is in the transfer. */
    public static double FIRE_LEAD_S = 0.04;
    /** Age of the odometry reading when the solver runs. */
    public static double ODOMETRY_LATENCY_S = 0.02; // the loop's own read-to-write delay is LOOP_WRITE_FRAC below
    /** Share of a loop from the odometry read (first in Robot.update) to the hardware writes (last), on the
     *  smoothed loop time: a slow loop sends the aim later, so it is aimed further ahead. */
    public static double LOOP_WRITE_FRAC = 1.0;
    /** Turret slew rate (rad/s at the turret; 1:1 with the servo now). */
    public static double TURRET_RATE = Turret.SERVO_TYPE.speed;
    /** Hood servo speed (rad/s at the servo); the launch angle moves this / Shooter.hoodGearRatio. */
    public static double HOOD_SERVO_RATE = nPriorityServo.ServoType.AXON_MINI.speed;

    // --- Robot motion. ---
    /** Alpha-beta tracker on the odometry velocity: how much of each new reading to take, and how fast the acceleration follows,
     *  per TRACK_REF_DT loop. Other loop times get the same settling time: alpha compounds per loop, beta scales with dt^2. */
    public static double TRACK_ALPHA = 0.45, TRACK_BETA = 0.1;
    public static double TRACK_REF_DT = 0.02;
    /** Share of the tracked acceleration used in the prediction (0 = constant velocity). Half, with TRACK_BETA 0.1:
     *  +3 points on unseen sim robots, from shots fired as the robot starts or changes speed. Neither helps alone. */
    public static double ACCEL_GAIN = 0.5;
    /** Anything past these is noise: in/s^2 and rad/s^2. */
    public static double MAX_ACCEL = 250, MAX_ANGULAR_ACCEL = 30;
    /** The prediction never speeds the robot past this (in/s). */
    public static double MAX_ROBOT_SPEED = 75;
    /** Noise shrink on the tracked velocity: scaled by |v|^2 / (|v|^2 + this^2), so a reading near the
     *  noise floor barely moves the aim while real motion passes almost untouched (in/s; 0 = off). */
    public static double VEL_DEADBAND = 6; // ~2x the per-axis noise; shrinks a real 30 in/s by 4%

    // --- Wheel. ---
    /** Low-pass on the raw wheel speed reading: 1 = raw. */
    public static double WHEEL_FILTER = 0.5;
    /** The wheel's closed-loop approach to its target: time constant (s) and acceleration cap (in/s^2).
     *  Infinite = aim at the wheel speed it has now: in the sim, predicting the approach lost to the
     *  reading's noise and the per-ball dip. */
    public static double WHEEL_TAU_S = Double.POSITIVE_INFINITY, WHEEL_MAX_ACCEL = 1500;

    // --- Shot choice and confidence. ---
    public static boolean PHYSICS_USE_TABLE = true;
    /** PHYSICS without the table: the wheel target that puts the hood at this launch angle. */
    public static double PREFERRED_LAUNCH_DEG = 55;
    /** The hood stays this far inside its travel before the wheel target is touched. */
    public static double HOOD_MARGIN_DEG = 3; // a 10 in/s wheel error moves a steep shot's angle 1-2 deg
    /** With the table: how far below its slowest measured speed (here or at the virtual distance) the model is trusted, in/s. */
    public static double MAX_WHEEL_EXTRAPOLATION = 30;
    /** 1-sigma errors the solver can't remove: wheel speed at release (in/s), shot-to-shot drag scatter
     *  (Cd; free-flight fits of the outdoor ball scatter by SD 0.08), tracked robot velocity (in/s), release time (s), aim (rad). */
    public static double WHEEL_SIGMA = 6, CD_SIGMA = 0.05, VEL_SIGMA = 1.5, TIMING_SIGMA_S = 0.015,
            AIM_SIGMA_RAD = Math.toRadians(0.4);
    /** Hold fire while the predicted 1-sigma miss (in) is above this. In the sim the estimate tracks the
     *  real mean miss (3.9 at 3.5-4.5) and shots it put above 6 never hit; 4.5-6 cost no hits, 4 and below starve. */
    public static double MAX_EXPECTED_MISS = 5;
    public static int VG_ITERATIONS = 5;
    public static double SOLVE_TOL_IN = 0.25;

    public static final class Shot {
        public boolean valid;
        /** Fire now: the aim is reachable, inside the hood's travel, the servos arrive in time, and the expected miss is small. */
        public boolean ready;
        /** Seconds from now the aim is for: AIM_LEAD_S + the turret / hood travel left. */
        public double releaseIn;
        /** Turret / hood travel left (s), the longer of the two. */
        public double travel;
        public String method = "", note = "";
        /** Field direction the turret points, and the same as a turret angle at the release heading. */
        public double fieldYaw, turretAngle;
        /** Launch angle from horizontal (rad), before Shooter.hoodAngleForLaunch. */
        public double launchAngle;
        public double wheelTarget, flightTime, solveMs;
        /** Wheel speed the hood is aimed for: the reading carried forward to the release. */
        public double wheelAtRelease;
        /** Predicted 1-sigma miss (in) from the errors above; NaN for the virtual goal. */
        public double expectedMiss = Double.NaN;
        public double virtualX, virtualY;
        /** PHYSICS with the table: ball speed scale fitted to the table here (1 = EXIT_EFFICIENCY is right). */
        public double speedScale = 1;
    }

    // Tracker state: field velocity and acceleration (x, y, heading).
    private double tvx, tvy, tw, tax, tay, taw;
    private boolean tracking;
    private double wheelEst = Double.NaN, lastWheelTarget = Double.NaN;
    private double lastYawOff = Double.NaN, lastPitch = Double.NaN, travel = 0;
    private double yawRate = 0;
    private double speedScale = 1, lastScale = Double.NaN;
    private double movedTarget = Double.NaN;
    private int loopsSinceWheelSolve = 99;
    private double loopEst = 0; // smoothed loop time (s): this loop's own length isn't known until it ends

    // Exit point and velocity at release, filled by predictRelease.
    private double ex, ey, ez, evx, evy, releaseHeading;
    private final double[] s = new double[BallFlight.N], out = new double[3], e = new double[2];
    private final BallFlight.Ball dragged = new BallFlight.Ball(0, 0, 0, 0, 0);

    /**
     * pose / fieldVel: odometry. dt: seconds since the last solve. wheelRaw: the wheel's latest speed
     * reading (in/s, unfiltered). turretNow, hoodNow: where the turret (Turret.getAngle) and the hood
     * (launch angle, rad; NaN if unknown) are now, for how long it takes them to get to the answer.
     */
    public Shot solve(Method method, Pose2d pose, Pose2d fieldVel, double dt, double wheelRaw,
                      double turretNow, double hoodNow, Vector3 target, ShotTable2 table, BallFlight.Ball ball) {
        long t0 = System.nanoTime();
        track(fieldVel, dt);
        if (dt > 0 && dt < 0.2) loopEst = loopEst == 0 ? dt : loopEst + 0.2 * (dt - loopEst);
        loopsSinceWheelSolve++;
        wheelEst = Double.isNaN(wheelEst) ? wheelRaw : wheelEst + (wheelRaw - wheelEst) * WHEEL_FILTER;
        Shot shot = null;
        double reach = 0;
        // Where the robot is at release depends on the servos' travel, which depends on the answer.
        for (int i = 0; i < 3; i++) {
            shot = new Shot();
            shot.releaseIn = AIM_LEAD_S + travel;
            predictRelease(pose, ODOMETRY_LATENCY_S + LOOP_WRITE_FRAC * loopEst + shot.releaseIn);
            // The turret's field swing at release: the target's bearing rate from the exit point. Not the
            // solved yaw's own rate: that feeds back through the swing term and runs away with EXIT_RADIUS.
            double rx = target.x - ex, ry = target.y - ey;
            yawRate = (ry * evx - rx * evy) / Math.max(1, rx * rx + ry * ry);
            double hold = Double.isNaN(lastWheelTarget) ? table.getFlywheelForDistance(
                    Math.hypot(target.x - ex, target.y - ey)) : lastWheelTarget;
            shot.wheelAtRelease = wheelAt(wheelEst, hold, shot.releaseIn);
            virtualGoal(target, table, shot.wheelAtRelease, ball, shot);
            if (method == Method.PHYSICS) physics(target, table, shot.wheelAtRelease, ball, shot);
            shot.turretAngle = Turret.fromFieldBearing(shot.fieldYaw, releaseHeading);
            reach = Turret.chooseReachable(shot.turretAngle, turretNow);
            double next = Math.abs(reach - turretNow) / TURRET_RATE;
            if (!Double.isNaN(hoodNow) && !Double.isNaN(shot.launchAngle))
                next = Math.max(next, Math.abs(shot.launchAngle - hoodNow) * Shooter.hoodGearRatio / HOOD_SERVO_RATE);
            boolean settled = Math.abs(next - travel) < 0.01;
            travel = next;
            if (settled) break;
        }
        shot.travel = travel;
        if (Math.abs(Math.IEEEremainder(reach - shot.turretAngle, 2 * Math.PI)) > Math.toRadians(0.5)) {
            shot.ready = false;
            shot.note = "turret can't reach this aim: turn the robot";
        } else if (shot.ready && travel > FIRE_LEAD_S) {
            shot.ready = false;
            shot.note = "turret / hood still travelling";
        }
        lastWheelTarget = shot.wheelTarget;
        shot.solveMs = (System.nanoTime() - t0) / 1e6;
        return shot;
    }

    /** Clears the tracker and warm starts, e.g. after a pose reset. */
    public void reset() {
        tracking = false;
        lastYawOff = lastPitch = lastScale = wheelEst = lastWheelTarget = movedTarget = Double.NaN;
        loopsSinceWheelSolve = 99;
        travel = yawRate = 0;
    }

    /** Alpha-beta step on the measured velocity; a long gap (or the first reading) restarts it. */
    void track(Pose2d z, double dt) {
        if (!tracking || !(dt > 0) || dt > 0.2) {
            tvx = z.x; tvy = z.y; tw = z.heading;
            tax = tay = taw = 0;
            tracking = true;
            return;
        }
        double k = dt / TRACK_REF_DT, alpha = 1 - Math.pow(1 - TRACK_ALPHA, k), beta = Math.min(1, TRACK_BETA * k * k);
        double rx = z.x - (tvx + tax * dt), ry = z.y - (tvy + tay * dt), rw = z.heading - (tw + taw * dt);
        tvx += tax * dt + alpha * rx;
        tvy += tay * dt + alpha * ry;
        tw += taw * dt + alpha * rw;
        tax += beta / dt * rx;
        tay += beta / dt * ry;
        taw += beta / dt * rw;
        double am = Math.hypot(tax, tay);
        if (am > MAX_ACCEL) { tax *= MAX_ACCEL / am; tay *= MAX_ACCEL / am; }
        taw = Math.max(-MAX_ANGULAR_ACCEL, Math.min(MAX_ANGULAR_ACCEL, taw));
    }

    /** Tracked velocity and acceleration, for telemetry. */
    public double[] trackedMotion() { return new double[]{tvx, tvy, tw, tax, tay, taw}; }

    /** The wheel t seconds ahead, closing on its target at 1/WHEEL_TAU_S, at most WHEEL_MAX_ACCEL. */
    static double wheelAt(double w, double target, double t) {
        double h = t / 4;
        for (int i = 0; i < 4; i++) {
            double dw = (target - w) * (1 - Math.exp(-h / WHEEL_TAU_S));
            w += Math.max(-WHEEL_MAX_ACCEL * h, Math.min(WHEEL_MAX_ACCEL * h, dw));
        }
        return w;
    }

    /** Robot t seconds ahead on the tracked velocity and (capped) acceleration. Acceleration stops mattering once the ball is out. */
    private void predictRelease(Pose2d pose, double t) {
        double ax = tax * ACCEL_GAIN, ay = tay * ACCEL_GAIN, aw = taw * ACCEL_GAIN;
        double v2 = tvx * tvx + tvy * tvy, shrink = v2 / (v2 + VEL_DEADBAND * VEL_DEADBAND + 1e-12);
        double cap = Math.max(MAX_ROBOT_SPEED, Math.sqrt(v2));
        double px = pose.x, py = pose.y, vx = tvx * shrink, vy = tvy * shrink, h = t / 4;
        for (int i = 0; i < 4; i++) {
            double nx = vx + ax * h, ny = vy + ay * h, sp = Math.hypot(nx, ny);
            if (sp > cap) { nx *= cap / sp; ny *= cap / sp; }
            px += (vx + nx) / 2 * h;
            py += (vy + ny) / 2 * h;
            vx = nx;
            vy = ny;
        }
        releaseHeading = pose.heading + tw * t + 0.5 * aw * t * t;
        double omega = tw + aw * t;
        double c = Math.cos(releaseHeading), sn = Math.sin(releaseHeading);
        double ox = TURRET_OFFSET_X * c - TURRET_OFFSET_Y * sn, oy = TURRET_OFFSET_X * sn + TURRET_OFFSET_Y * c;
        ex = px + ox;
        ey = py + oy;
        ez = EXIT_HEIGHT;
        evx = vx - omega * oy; // omega z x r
        evy = vy + omega * ox;
    }

    private void virtualGoal(Vector3 target, ShotTable2 table, double wheelSpeed, BallFlight.Ball ball, Shot shot) {
        double vx = target.x, vy = target.y, d = 0, tof = 0;
        for (int i = 0; i < VG_ITERATIONS; i++) {
            d = Math.hypot(vx - ex, vy - ey);
            tof = stationaryFlightTime(d, table, ball);
            vx = target.x - evx * tof;
            vy = target.y - evy * tof;
        }
        d = Math.hypot(vx - ex, vy - ey);
        shot.method = "virtual goal";
        shot.valid = shot.ready = true;
        shot.virtualX = vx;
        shot.virtualY = vy;
        shot.flightTime = tof;
        shot.fieldYaw = Math.atan2(vy - ey, vx - ex);
        shot.wheelTarget = table.getFlywheelForDistance(d);
        shot.launchAngle = table.getLaunchAngleForDistanceAndFlywheel(d, wheelSpeed);
    }

    // Stationary flight time by whole inch of distance, refilled when the table, ball or exit changes.
    private final double[] tofCache = new double[256];
    private ShotTable2 tofTable;
    private BallFlight.Ball tofBall;
    private double tofKey = Double.NaN;

    /** Flight time of the table's stationary shot over horizontal distance d, interpolated between whole inches. */
    private double stationaryFlightTime(double d, ShotTable2 table, BallFlight.Ball ball) {
        // Any model change moves this sum (no allocation in the loop).
        double key = BallFlight.EXIT_EFFICIENCY * 1e3 + BallFlight.ETA_PER_WHEEL * 1e8 + BallFlight.LAUNCH_OFFSET_DEG * 7
                + BallFlight.ETA_PER_DEG * 3e5 + BallFlight.SPIN_RATIO * 1e4 + ez + ball.cd * 1e6 + ball.clMax * 1e7;
        if (table != tofTable || ball != tofBall || key != tofKey) {
            java.util.Arrays.fill(tofCache, Double.NaN);
            tofTable = table;
            tofBall = ball;
            tofKey = key;
        }
        int i = (int) Math.floor(d);
        if (i < 0 || i + 1 >= tofCache.length) return flightTime(d, table, ball);
        if (Double.isNaN(tofCache[i])) tofCache[i] = flightTime(i, table, ball);
        if (Double.isNaN(tofCache[i + 1])) tofCache[i + 1] = flightTime(i + 1, table, ball);
        return tofCache[i] + (tofCache[i + 1] - tofCache[i]) * (d - i);
    }

    /** Flight time of the table's stationary shot over horizontal distance d (vacuum fallback if it lands short). */
    private double flightTime(double d, ShotTable2 table, BallFlight.Ball ball) {
        double w = table.getFlywheelForDistance(d);
        double pitch = table.getLaunchAngleForDistanceAndFlywheel(d, w);
        BallFlight.launch(s, 0, 0, ez, 0, pitch, w, 0, 0, ball);
        double t = BallFlight.timeToHorizontalDistance(s, d, ball);
        if (Double.isNaN(t)) t = d / Math.max(1, BallFlight.EXIT_EFFICIENCY * w * Math.cos(pitch));
        return t;
    }

    private void physics(Vector3 target, ShotTable2 table, double wheel, BallFlight.Ball ball, Shot shot) {
        double bearing = Math.atan2(target.y - ey, target.x - ex);
        double d = Math.hypot(target.x - ex, target.y - ey);
        double lo = Shooter.minLaunchAngle(), hi = Shooter.maxLaunchAngle(), m = Math.toRadians(HOOD_MARGIN_DEG);
        double designPitch = Math.toRadians(PREFERRED_LAUNCH_DEG);
        speedScale = 1;
        double wLo = 0; // slowest speed the model is trusted at
        if (PHYSICS_USE_TABLE) {
            // Anchor the model to the measured table: fit the one ball-speed scale that makes the model land
            // the tuned stationary shot at the virtual distance (the stationary shot the moving one is closest
            // to). Use the row's own tuned speed, not the current wheel: interpolating the table in wheel speed
            // near the trajectory fold puts degrees of error into the fit (8-20 in misses at 55 in/s in the sim).
            double dFit = table.clampDistance(Math.hypot(shot.virtualX - ex, shot.virtualY - ey));
            double[] range = table.getFlywheelRange(dFit), here = table.getFlywheelRange(d);
            wLo = Math.min(range[0], here[0]) - MAX_WHEEL_EXTRAPOLATION;
            double wFit = table.getFlywheelForDistance(dFit);
            double pFit = table.getLaunchAngleForDistanceAndFlywheel(dFit, wFit);
            Vector3 anchor = new Vector3(ex + dFit * Math.cos(bearing), ey + dFit * Math.sin(bearing), target.z);
            // The table was measured standing still, from the exit point with no swing: fit it that way.
            double k = root(q -> { speedScale = q; return miss(bearing, pFit, wFit, 0, 0, 0, anchor, ball, e) ? e[0] : -1e3; },
                    Double.isNaN(lastScale) ? 1 : lastScale, 0.05, 0.4, 2.5);
            speedScale = Double.isNaN(k) ? 1 : k;
            lastScale = k;
            if (Double.isNaN(k)) shot.note = "table and model disagree here: check EXIT_EFFICIENCY / the table row";
            designPitch = table.getLaunchAngleForDistanceAndFlywheel(d, table.getFlywheelForDistance(d));
        }
        shot.speedScale = speedScale;
        if (designPitch < lo || designPitch > hi)
            shot.note = String.format(java.util.Locale.US, "design launch %.1f deg is outside the hood's %.1f..%.1f",
                    Math.toDegrees(designPitch), Math.toDegrees(lo), Math.toDegrees(hi));
        designPitch = Math.max(lo + m, Math.min(hi - m, designPitch));
        // The speed to hold: the stationary shot's, so the wheel only sees the slow change with distance.
        double wHold = table.getFlywheelForDistance(d);
        if (!PHYSICS_USE_TABLE) {
            double[] h = {bearing, designPitch, shot.wheelTarget};
            wHold = aim(h, true, 0, 0, evx, evy, target, ball) ? h[2] : shot.wheelTarget;
        }

        // Hood and turret: aim at the wheel's predicted speed, inside the hood's travel.
        double[] p = {
                Double.isNaN(lastYawOff) ? shot.fieldYaw : bearing + lastYawOff,
                Double.isNaN(lastPitch) ? designPitch : lastPitch, wheel};
        boolean hit = aim(p, false, lo, hi, evx, evy, target, ball);
        if (!hit && !Double.isNaN(lastPitch)) { // a stale warm start can sit on the wrong side of a fold: start cold once
            p[0] = shot.fieldYaw;
            p[1] = designPitch;
            p[2] = wheel;
            hit = aim(p, false, lo, hi, evx, evy, target, ball);
        }
        double tof = out[2];

        // Wheel target: hold wHold while the hood can absorb the motion there (with margin); when it
        // can't, the speed (and yaw with it) that puts the hood HOOD_MARGIN inside the limit it's running into.
        double[] q = {hit ? p[0] : shot.fieldYaw, hit ? p[1] : designPitch, wHold};
        shot.wheelTarget = wHold;
        // The wheel already sits at the hold speed with the hood inside the margins: that is the hold check's answer.
        boolean holdOk = hit && Math.abs(wheel - wHold) < HOLD_SHORTCUT && p[1] >= lo + m && p[1] <= hi - m
                || aim(q, false, lo + m, hi - m, evx, evy, target, ball);
        if (!holdOk && loopsSinceWheelSolve < WHEEL_RESOLVE_LOOPS && !Double.isNaN(movedTarget)) {
            shot.wheelTarget = movedTarget; // the wheel can't follow faster than this anyway
            if (shot.note.isEmpty()) shot.note = "hood out of travel for this motion: wheel target moved";
        } else if (!holdOk) {
            // The hood edge it's running into; with no aim at all at wHold, whichever edge needs the smaller
            // speed change. Either way the target moves continuously as the motion grows.
            boolean any = aim(q, false, MIN_PITCH, MAX_PITCH, evx, evy, target, ball);
            double[] edges = any ? new double[]{Math.max(lo + m, Math.min(hi - m, q[1]))} : new double[]{lo + m, hi - m};
            double best = Double.NaN, yaw = q[0];
            for (double edge : edges) {
                double[] c = {yaw, edge, Double.isNaN(lastWheelTarget) ? wHold : lastWheelTarget};
                if (!aim(c, true, 0, 0, evx, evy, target, ball)) continue;
                if (Double.isNaN(best) || Math.abs(c[2] - wHold) < Math.abs(best - wHold)) best = c[2];
            }
            loopsSinceWheelSolve = 0;
            if (!Double.isNaN(best)) {
                shot.wheelTarget = movedTarget = Math.max(wLo, best);
                if (shot.note.isEmpty()) shot.note = shot.wheelTarget == best
                        ? "hood out of travel for this motion: wheel target moved"
                        : "this motion needs a wheel speed the table never measured here";
            }
        }
        if (holdOk) movedTarget = Double.NaN;
        // Near the slowest speed that reaches, a small model error is a big miss: don't guess out there.
        hit &= wheel >= wLo;
        if (!hit) {
            lastYawOff = lastPitch = Double.NaN;
            shot.ready = false;
            if (shot.note.isEmpty()) shot.note = "no aim inside the hood's travel at this wheel speed yet";
            // Best effort, so a ball already in the transfer still gets the nearest aim (not a jump to the virtual goal).
            double[] b = {shot.fieldYaw, designPitch, wheel};
            if (aim(b, false, MIN_PITCH, MAX_PITCH, evx, evy, target, ball)) {
                shot.fieldYaw = b[0];
                shot.launchAngle = Math.max(lo, Math.min(hi, b[1]));
                shot.method = "physics (best effort)";
            }
            return;
        }
        lastYawOff = p[0] - bearing;
        lastPitch = p[1];
        shot.fieldYaw = p[0];
        shot.launchAngle = p[1];
        shot.method = PHYSICS_USE_TABLE ? "physics (table-anchored)" : "physics";
        shot.flightTime = tof;
        shot.expectedMiss = expectedMiss(p, wheel, d, tof, target, ball);
        shot.ready = shot.expectedMiss <= MAX_EXPECTED_MISS;
        if (!shot.ready) shot.note = String.format(java.util.Locale.US, "expected miss %.1f in: holding fire", shot.expectedMiss);
    }

    /**
     * 1-sigma miss from what the aim can't control: the shot's along-range sensitivity to wheel speed and
     * to drag (two extra flights), plus the robot velocity error carried for the flight time, the release
     * time error at the exit point's speed, and aim error over the distance. A steep shot near the slowest
     * speed that reaches, a long flight, or a wheel still changing all show up here.
     */
    private double expectedMiss(double[] p, double wheel, double d, double tof, Vector3 target, BallFlight.Ball ball) {
        double dw = 10, dcd = 0.05;
        double perW = miss(p[0], p[1], wheel + dw, evx, evy, yawRate, target, ball, e) ? e[0] / dw : 1;
        dragged.diameterIn = ball.diameterIn;
        dragged.massKg = ball.massKg;
        dragged.cd = ball.cd + dcd;
        dragged.clPerSpin = ball.clPerSpin;
        dragged.clMax = ball.clMax;
        double perCd = miss(p[0], p[1], wheel, evx, evy, yawRate, target, dragged, e) ? e[0] / dcd : 200;
        double sw = WHEEL_SIGMA + 0.3 * Math.abs(wheel - wheelEst); // a wheel still on its way is less certain
        double sv = VEL_SIGMA + 0.5 * Math.hypot(tax, tay) * AIM_LEAD_S;
        double v = Math.hypot(evx, evy);
        double var = sq(perW * sw) + sq(perCd * CD_SIGMA) + 2 * sq(tof * sv) + sq(v * TIMING_SIGMA_S) + sq(d * AIM_SIGMA_RAD);
        return Math.sqrt(var);
    }

    private static double sq(double x) { return x * x; }

    /** Ball's descending crossing of the target height, as (along, across) miss from the target. False if it never gets there. */
    private boolean miss(double yaw, double pitch, double wheel, double vx, double vy, double swing,
                         Vector3 target, BallFlight.Ball ball, double[] e) {
        double c = Math.cos(yaw), sn = Math.sin(yaw);
        BallFlight.launch(s, ex + EXIT_RADIUS * c, ey + EXIT_RADIUS * sn, ez, yaw, pitch, wheel * speedScale,
                vx - swing * EXIT_RADIUS * sn, vy + swing * EXIT_RADIUS * c, ball);
        if (!BallFlight.crossDescending(s, target.z, ball, out)) return false;
        double bx = target.x - ex, by = target.y - ey, bl = Math.hypot(bx, by);
        bx /= bl;
        by /= bl;
        double dx = out[0] - target.x, dy = out[1] - target.y;
        e[0] = dx * bx + dy * by;
        e[1] = -dx * by + dy * bx;
        return true;
    }

    private interface Fn { double at(double x); }

    /**
     * Solves p = {yaw, pitch, wheel} in place: yaw by secant steps on the cross-range miss, and the
     * along-range miss by a bracketed root on either the pitch (kept in pitchLo..pitchHi, branch nearest
     * p[1]) or, with solveWheel, the wheel speed at fixed pitch (more speed always carries farther there).
     */
    private boolean aim(double[] p, boolean solveWheel, double pitchLo, double pitchHi, double vx, double vy,
                        Vector3 target, BallFlight.Ball ball) {
        double dist = Math.hypot(target.x - ex, target.y - ey);
        double bearing = Math.atan2(target.y - ey, target.x - ex);
        double prevYaw = Double.NaN, prevCross = 0, sw = yawRate;
        int halvings = 0;
        for (int it = 0; it < MAX_ITERATIONS; it++) {
            final double yaw = p[0], pitch = p[1], wheel = p[2];
            double x = solveWheel
                    // never reaching the height counts as short
                    ? root(w -> miss(yaw, pitch, w, vx, vy, sw, target, ball, e) ? e[0] : -1e3, wheel, 25, 100, 1200)
                    : root(q -> miss(yaw, q, wheel, vx, vy, sw, target, ball, e) ? e[0] : Double.NaN,
                            pitch, PITCH_STEP, pitchLo, pitchHi);
            if (Double.isNaN(x)) {
                // It reaches the height but nothing in range zeroes the along-range miss: the yaw only moves
                // it sideways, so past the first try that is the answer. Otherwise the lead may be far off:
                // halve it, twice at most.
                if ((sawFinite && it > 0) || ++halvings > 2) return false;
                p[0] = bearing + (yaw - bearing) / 2;
                prevYaw = Double.NaN;
                continue;
            }
            p[solveWheel ? 2 : 1] = x;
            double cross = e[1]; // root()'s last flight was at x
            if (Math.abs(cross) < SOLVE_TOL_IN) return true;
            // Turning left (yaw up) moves the ball left (cross up), about dist inches per radian.
            double slope = Double.isNaN(prevYaw) ? dist : (cross - prevCross) / (yaw - prevYaw);
            if (!Double.isFinite(slope) || Math.abs(slope) < 1e-6) slope = dist;
            prevYaw = yaw;
            prevCross = cross;
            p[0] = yaw - cross / slope;
        }
        return false;
    }

    static final int MAX_ITERATIONS = 10, MAX_SCAN = 25;
    /** A moved wheel target is re-solved every this many loops, not every loop. */
    static final int WHEEL_RESOLVE_LOOPS = 3;
    /** in/s: within this of the hold speed, the main aim stands in for the hold check. */
    static final double HOLD_SHORTCUT = 5;
    static final double PITCH_STEP = Math.toRadians(2), MIN_PITCH = Math.toRadians(5), MAX_PITCH = Math.toRadians(88);

    /** Whether the last failed root() saw any finite value (it reaches, just not to zero) or only NaN. */
    private static boolean sawFinite;

    /** Root of f nearest seed, scanning outward in steps; the last f evaluated is at the returned root. NaN never brackets one. */
    private static double root(Fn f, double seed, double step, double lo, double hi) {
        seed = Math.max(lo, Math.min(hi, seed));
        double fs = f.at(seed);
        sawFinite = !Double.isNaN(fs);
        if (!Double.isNaN(fs) && Math.abs(fs) < SOLVE_TOL_IN) return seed;
        double up = seed, fUp = fs, dn = seed, fDn = fs;
        for (int k = 1; k <= MAX_SCAN && (up < hi || dn > lo); k++) {
            if (up < hi) { // last step lands on the limit itself, so a root just inside it is found
                double x = Math.min(hi, seed + k * step), fx = f.at(x);
                sawFinite |= !Double.isNaN(fx);
                if (brackets(fUp, fx)) return refine(f, up, fUp, x, fx);
                up = x;
                fUp = fx;
            }
            if (dn > lo) {
                double x = Math.max(lo, seed - k * step), fx = f.at(x);
                sawFinite |= !Double.isNaN(fx);
                if (brackets(fx, fDn)) return refine(f, x, fx, dn, fDn);
                dn = x;
                fDn = fx;
            }
        }
        return Double.NaN;
    }

    private static boolean brackets(double a, double b) {
        return !Double.isNaN(a) && !Double.isNaN(b) && (a > 0) != (b > 0);
    }

    /** Illinois false position inside a sign change. */
    private static double refine(Fn f, double a, double fa, double b, double fb) {
        int side = 0;
        for (int i = 0; i < 30; i++) {
            double c = (a * fb - b * fa) / (fb - fa);
            double fc = f.at(c);
            if (Double.isNaN(fc)) {
                c = (a + b) / 2;
                fc = f.at(c);
                if (Double.isNaN(fc)) return Double.NaN;
            }
            if (Math.abs(fc) < SOLVE_TOL_IN) return c;
            if ((fc > 0) == (fb > 0)) {
                b = c;
                fb = fc;
                if (side == -1) fa /= 2;
                side = -1;
            } else {
                a = c;
                fa = fc;
                if (side == 1) fb /= 2;
                side = 1;
            }
        }
        return Double.NaN;
    }
}
