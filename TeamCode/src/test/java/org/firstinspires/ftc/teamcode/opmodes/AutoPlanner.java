package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Turret;
import org.firstinspires.ftc.teamcode.utils.Globals;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Plans the autos: the most points in 30 s, then the least time. Red frame (field inches, +x the audience
 * wall, red wall y = -72); blue is the same route turned 180 deg.
 *
 * Each volley is the 4 preloads / 4 picked up and tips the hive (the team measured <= 4 tip it), so the up
 * cell alternates: +x first (Figure 10-2: the cell pointing at a flower starts down), then -x, then +x.
 * A plan is start -> shoot -> [pickup -> shoot]* -> park, solved exactly as a layered shortest-time search:
 * every legal start (G304), every shoot spot on a GRID grid with a heading that keeps the turret in its
 * window, both approaches to each flower. Drives go around the HIVE frame (49.46 x 38.95 in, §9.6.1).
 *
 * Run: java ... AutoPlanner  (prints every strategy's best route, both partner modes).
 * Timing constants are estimates: replace them with timed runs and re-plan.
 */
public class AutoPlanner {
    // ---- robot timing (estimates) ----
    static double V_FWD = 81.5 * 0.85, V_STRAFE = 68.6 * 0.85; // in/s: Pedro's measured top speeds, derated
    static double ACCEL = 70, TURN_RATE = 4, SETTLE_S = 0.35, CORNER_S = 0.15;
    static double SPINUP_S = 1.2, AIM_S = 0.3, VOLLEY_S = 1.0, TIP_SETTLE_S = 0.5;
    static double GARDEN_SWEEP_SPEED = 15, FLOWER_PICK_S = 2.5, SPILL_CHASE_S = 4.0;
    static double BUDGET_S = 28.5; // 1.5 s spare out of 30
    // ---- field ----
    static double SHOT_MIN = 34, SHOT_MAX = 48; // inside the shot table's measured 32.8..50 in, not on its ends
    /** Every shoot spot reaches both cells, so a volley that doesn't tip still leaves a good shot. */
    static boolean BOTH_CELLS = true;
    static int MAX_PICKS = 4;
    static final double W = Globals.ROBOT_WIDTH, L = Globals.ROBOT_LENGTH;
    /** Robot centre keep-out around the frame (|x| 19.5, |y| 24.7) + the robot's half-diagonal + 2 in. */
    static final double KX = 19.5 + Math.hypot(W, L) / 2 + 2, KY = 24.73 + Math.hypot(W, L) / 2 + 2;
    static final double OWN_HALF_Y = -Math.hypot(W, L) / 2; // centre stays this far into our half
    static final double LANE_X = Math.hypot(W, L) / 2; // partner-safe: our whole robot stays at x >= 0
    static final double GRID = 3, HEADING_STEP = Math.toRadians(15), TURRET_MARGIN = Math.toRadians(8);

    enum Pick { GARDEN, FLOWER_WALL, FLOWER_REAR, SPILL }

    /** x, y, heading. */
    static final class P {
        final double x, y, h;
        P(double x, double y, double h) { this.x = x; this.y = y; this.h = h; }
        @Override public String toString() { return String.format(Locale.US, "(%.1f, %.1f, %.0f deg)", x, y, Math.toDegrees(h)); }
    }

    /** One way to do a pickup: drive to entry, then entry -> exit takes pickTime. */
    static final class Option {
        final P entry, exit;
        final double pickTime;
        Option(P entry, P exit, double pickTime) { this.entry = entry; this.exit = exit; this.pickTime = pickTime; }
    }

    // ---------------- geometry ----------------

    static boolean insideKeepOut(double x, double y) { return Math.abs(x) < KX - 1e-6 && Math.abs(y) < KY - 1e-6; }

    /** Does segment a-b pass through the keep-out's interior? (Liang-Barsky on the slightly shrunk box.) */
    static boolean hits(double ax, double ay, double bx, double by) {
        double kx = KX - 1e-6, ky = KY - 1e-6, t0 = 0, t1 = 1, dx = bx - ax, dy = by - ay;
        double[] p = {-dx, dx, -dy, dy}, q = {ax + kx, kx - ax, ay + ky, ky - ay};
        for (int i = 0; i < 4; i++) {
            if (Math.abs(p[i]) < 1e-12) { if (q[i] <= 0) return false; continue; }
            double r = q[i] / p[i];
            if (p[i] < 0) t0 = Math.max(t0, r); else t1 = Math.min(t1, r);
            if (t0 >= t1) return false;
        }
        return t1 - t0 > 1e-9;
    }

    static final double[][] CORNERS = {{KX, -KY}, {-KX, -KY}, {KX, KY}, {-KX, KY}};

    /** Shortest polyline a -> b around the keep-out: the corner points it bends at (0, 1 or 2). */
    static double[][] route(double ax, double ay, double bx, double by) {
        if (!hits(ax, ay, bx, by)) return new double[0][];
        double best = Double.MAX_VALUE;
        double[][] bestR = null;
        for (double[] c : CORNERS) {
            if (hits(ax, ay, c[0], c[1]) || hits(c[0], c[1], bx, by)) continue;
            double l = Math.hypot(c[0] - ax, c[1] - ay) + Math.hypot(bx - c[0], by - c[1]);
            if (l < best) { best = l; bestR = new double[][]{c}; }
        }
        for (double[] c : CORNERS) for (double[] d : CORNERS) {
            if (c == d || hits(ax, ay, c[0], c[1]) || hits(c[0], c[1], d[0], d[1]) || hits(d[0], d[1], bx, by)) continue;
            double l = Math.hypot(c[0] - ax, c[1] - ay) + Math.hypot(d[0] - c[0], d[1] - c[1]) + Math.hypot(bx - d[0], by - d[1]);
            if (l < best) { best = l; bestR = new double[][]{c, d}; }
        }
        return bestR;
    }

    /** Top speed with the travel direction phi off the robot's front: the forward / strafe ellipse. */
    static double vmax(double phi) {
        double c = Math.cos(phi) / V_FWD, s = Math.sin(phi) / V_STRAFE;
        return 1 / Math.sqrt(c * c + s * s);
    }

    static double trapezoid(double len, double v) {
        return len < v * v / ACCEL ? 2 * Math.sqrt(len / ACCEL) : len / v + v / ACCEL;
    }

    /** Drive time a -> b around the frame, turning a.h -> b.h linearly along the way, then settling. */
    static double drive(P a, P b) {
        double[][] r = route(a.x, a.y, b.x, b.y);
        if (r == null) return Double.MAX_VALUE;
        double[][] pts = new double[r.length + 2][];
        pts[0] = new double[]{a.x, a.y};
        System.arraycopy(r, 0, pts, 1, r.length);
        pts[pts.length - 1] = new double[]{b.x, b.y};
        double len = 0, v = Double.MAX_VALUE, dh = Math.IEEEremainder(b.h - a.h, 2 * Math.PI);
        for (int i = 0; i + 1 < pts.length; i++) len += Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
        double done = 0;
        for (int i = 0; i + 1 < pts.length; i++) {
            double sl = Math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]);
            if (sl < 1e-9) continue;
            double dir = Math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]);
            double hMid = a.h + dh * (done + sl / 2) / len; // heading halfway along this leg
            v = Math.min(v, vmax(dir - hMid));
            done += sl;
        }
        double t = len < 1e-9 ? 0 : trapezoid(len, v) + r.length * CORNER_S;
        return Math.max(t, Math.abs(dh) / TURN_RATE) + SETTLE_S;
    }

    /** The polyline drive() times, for the autos to follow. */
    static List<double[]> waypoints(P a, P b) {
        List<double[]> w = new ArrayList<>();
        double[][] r = route(a.x, a.y, b.x, b.y);
        if (r != null) w.addAll(Arrays.asList(r));
        return w;
    }

    // ---------------- the field's places ----------------

    static double[] cell(int side) {
        double[] c = {side * BiobuzzField.HIVE_CELL_X, -BiobuzzField.HIVE_PIVOT_Y};
        return c;
    }

    static boolean turretReaches(P p, int side) {
        double[] c = cell(side);
        double want = Turret.fromFieldBearing(Math.atan2(c[1] - p.y, c[0] - p.x), p.h);
        double lo = Turret.MIN_ANGLE + TURRET_MARGIN, hi = Turret.MAX_ANGLE - TURRET_MARGIN;
        double w = Math.IEEEremainder(want, 2 * Math.PI);
        return (w >= lo && w <= hi) || (w + 2 * Math.PI >= lo && w + 2 * Math.PI <= hi) || (w - 2 * Math.PI >= lo && w - 2 * Math.PI <= hi);
    }

    static boolean inField(double x, double y) {
        double m = Math.hypot(W, L) / 2;
        return Math.abs(x) <= 72 - m && y >= -72 + m && y <= OWN_HALF_Y;
    }

    /** Shoot spots for the cell on this side: in range, clear of the frame, turret in its window. */
    static List<P> shootSpots(int side, boolean partnerSafe) {
        List<P> out = new ArrayList<>();
        for (double x = -60; x <= 60; x += GRID) for (double y = -60; y <= -10; y += GRID) {
            if (!inRange(x, y, side) || BOTH_CELLS && !inRange(x, y, -side) || insideKeepOut(x, y) || !inField(x, y)) continue;
            if (partnerSafe && x < LANE_X) continue;
            for (double h = -Math.PI; h < Math.PI - 1e-9; h += HEADING_STEP) {
                P p = new P(x, y, h);
                if (turretReaches(p, side) && (!BOTH_CELLS || turretReaches(p, -side))) out.add(p);
            }
        }
        return out;
    }

    static boolean inRange(double x, double y, int side) {
        double[] c = cell(side);
        double d = Math.hypot(c[0] - x, c[1] - y);
        return d >= SHOT_MIN && d <= SHOT_MAX;
    }

    /** G304: touching a wall square-on, on our half, not in the loading zone, clear of the flowers and the garden. */
    static boolean legalStart(P p, boolean partnerSafe) {
        boolean along = Math.abs(Math.cos(p.h)) > 0.5; // front along x
        double ex = along ? L / 2 : W / 2, ey = along ? W / 2 : L / 2;
        double x0 = p.x - ex, x1 = p.x + ex, y0 = p.y - ey, y1 = p.y + ey;
        boolean square = Math.abs(Math.sin(2 * p.h)) < 1e-6;
        boolean touching = Math.abs(y0 + 72) < 0.6 || Math.abs(x1 - 72) < 0.6 || Math.abs(x0 + 72) < 0.6;
        return square && touching && x0 >= -72 - 1e-6 && x1 <= 72 + 1e-6 && y0 >= -72 - 1e-6
                && y1 <= 0                                                   // own half
                && !(x1 > -48 && x0 < -24 && y0 < -61)                       // loading zone
                && !(x1 > 24 - 5 && x0 < 24 + 5 && y0 < -72 + 9)             // red wall flower (+1 in gap)
                && !(x0 < -72 + 9 && y1 > -24 - 5 && y0 < -24 + 5)           // rear flower
                && !(x1 > 69 && y0 < -49)                                     // garden pollen
                && !(partnerSafe && x0 < 0);
    }

    static List<P> starts(boolean partnerSafe) {
        List<P> out = new ArrayList<>();
        for (double h : new double[]{0, Math.PI / 2, Math.PI, -Math.PI / 2}) {
            boolean along = Math.abs(Math.cos(h)) > 0.5;
            double ex = along ? L / 2 : W / 2, ey = along ? W / 2 : L / 2;
            List<double[]> spots = new ArrayList<>();
            for (double x = -72 + ex; x <= 72 - ex; x += 2) spots.add(new double[]{x, -72 + ey}); // red wall
            for (double y = -72 + ey; y <= -ey; y += 2) { spots.add(new double[]{72 - ex, y}); spots.add(new double[]{-72 + ex, y}); }
            for (double[] s : spots) {
                P p = new P(s[0], s[1], h);
                if (legalStart(p, partnerSafe)) out.add(p);
            }
        }
        return out;
    }

    static List<Option> options(Pick k, int downSide) {
        List<Option> o = new ArrayList<>();
        switch (k) {
            case GARDEN: { // drive along the audience wall into the red corner, intake first
                double x = 72 - W / 2 - 1, yIn = -46, yOut = -72 + L / 2 + 0.5;
                o.add(new Option(new P(x, yIn, -Math.PI / 2), new P(x, yOut, -Math.PI / 2), (yIn - yOut) / GARDEN_SWEEP_SPEED));
                break;
            }
            case FLOWER_WALL: { // (24, -72): front to it, along the red wall, from either side
                double y = -72 + W / 2 + 0.5;
                o.add(flower(new P(24 - L / 2 - 1.5, y, 0)));
                o.add(flower(new P(24 + L / 2 + 1.5, y, Math.PI)));
                break;
            }
            case FLOWER_REAR: { // (-72, -24): front to it, along the rear wall
                double x = -72 + W / 2 + 0.5;
                o.add(flower(new P(x, -24 - L / 2 - 1.5, Math.PI / 2)));
                o.add(flower(new P(x, -24 + L / 2 + 1.5, -Math.PI / 2)));
                break;
            }
            case SPILL: { // the cell that just went down drops its load: start the chase facing it
                double[] c = cell(downSide);
                double px = downSide * 40, py = -44;
                P p = new P(px, py, Math.atan2(c[1] - py, c[0] - px));
                o.add(new Option(p, p, TIP_SETTLE_S + SPILL_CHASE_S));
                break;
            }
        }
        return o;
    }

    static Option flower(P p) { return new Option(p, p, FLOWER_PICK_S); }

    /** The field's park pose (partly in the loading zone, off the wall), facing either way along the wall. */
    static P[] parks() {
        double x = BiobuzzField.RED_PARK.x(), y = BiobuzzField.RED_PARK.y();
        return new P[]{new P(x, y, 0), new P(x, y, Math.PI)};
    }

    // ---------------- the search ----------------

    static final class Plan {
        String name;
        boolean partnerSafe;
        int points;
        double time;
        P start;
        List<P> shots = new ArrayList<>();
        List<Pick> picks = new ArrayList<>();
        List<Option> pickOptions = new ArrayList<>();
        P park; // null: no time to park
        List<String> timeline = new ArrayList<>();
    }

    /** Best plan for this pickup order. */
    static Plan solve(List<Pick> order, boolean partnerSafe) {
        int volleys = order.size() + 1;
        // layer 0: starts
        List<P> starts = starts(partnerSafe);
        List<P>[] spots = new List[volleys];
        for (int v = 0; v < volleys; v++) spots[v] = shootSpots(v % 2 == 0 ? 1 : -1, partnerSafe);

        // Forward DP. cost[v][i] = earliest end of volley v at spot i; back pointers to rebuild.
        double[][] cost = new double[volleys][];
        int[][] fromIdx = new int[volleys][];
        int[][] viaOpt = new int[volleys][];
        cost[0] = new double[spots[0].size()];
        fromIdx[0] = new int[spots[0].size()];
        for (int i = 0; i < spots[0].size(); i++) {
            P a = spots[0].get(i);
            double best = Double.MAX_VALUE;
            int bs = -1;
            for (int s = 0; s < starts.size(); s++) {
                double t = Math.max(drive(starts.get(s), a) + AIM_S, SPINUP_S);
                if (t < best) { best = t; bs = s; }
            }
            cost[0][i] = best + VOLLEY_S;
            fromIdx[0][i] = bs;
        }
        for (int v = 1; v < volleys; v++) {
            Pick k = order.get(v - 1);
            int downSide = (v - 1) % 2 == 0 ? 1 : -1; // the cell volley v-1 tipped
            List<Option> opts = options(k, downSide);
            if (k == Pick.FLOWER_REAR && partnerSafe) return null;
            // best arrival at each option's exit
            double[] optEnd = new double[opts.size()];
            int[] optFrom = new int[opts.size()];
            for (int o = 0; o < opts.size(); o++) {
                optEnd[o] = Double.MAX_VALUE;
                Option op = opts.get(o);
                if (partnerSafe && op.entry.x < LANE_X) { continue; }
                for (int i = 0; i < spots[v - 1].size(); i++) {
                    if (cost[v - 1][i] == Double.MAX_VALUE) continue;
                    double t = cost[v - 1][i] + drive(spots[v - 1].get(i), op.entry) + op.pickTime
                            + (op.exit != op.entry ? 0 : 0);
                    if (t < optEnd[o]) { optEnd[o] = t; optFrom[o] = i; }
                }
            }
            cost[v] = new double[spots[v].size()];
            fromIdx[v] = new int[spots[v].size()];
            viaOpt[v] = new int[spots[v].size()];
            for (int j = 0; j < spots[v].size(); j++) {
                double best = Double.MAX_VALUE;
                int bo = -1;
                for (int o = 0; o < opts.size(); o++) {
                    if (optEnd[o] == Double.MAX_VALUE) continue;
                    double t = optEnd[o] + drive(opts.get(o).exit, spots[v].get(j)) + AIM_S + VOLLEY_S;
                    if (t < best) { best = t; bo = o; }
                }
                cost[v][j] = best;
                viaOpt[v][j] = bo;
                fromIdx[v][j] = bo < 0 ? -1 : optFrom[bo];
            }
        }
        // park (or not)
        int last = volleys - 1;
        double bestPark = Double.MAX_VALUE, bestNoPark = Double.MAX_VALUE;
        int lp = -1, ln = -1;
        P parkPose = null;
        for (int j = 0; j < spots[last].size(); j++) {
            if (cost[last][j] < bestNoPark) { bestNoPark = cost[last][j]; ln = j; }
            for (P pk : parks()) {
                double t = cost[last][j] + drive(spots[last].get(j), pk);
                if (t < bestPark) { bestPark = t; lp = j; parkPose = pk; }
            }
        }
        boolean park = bestPark <= BUDGET_S;
        if (!park && bestNoPark > BUDGET_S) return null;
        int j = park ? lp : ln;

        Plan plan = new Plan();
        plan.partnerSafe = partnerSafe;
        plan.time = park ? bestPark : bestNoPark;
        plan.points = 3 + 20 * volleys + (park ? 5 : 0);
        plan.park = park ? parkPose : null;
        plan.picks.addAll(order);
        P[] shots = new P[volleys];
        Option[] chosen = new Option[volleys];
        for (int v = last; v >= 0; v--) {
            shots[v] = spots[v].get(j);
            if (v == 0) { plan.start = starts.get(fromIdx[0][j]); break; }
            int downSide = (v - 1) % 2 == 0 ? 1 : -1;
            chosen[v] = options(order.get(v - 1), downSide).get(viaOpt[v][j]);
            j = fromIdx[v][j];
        }
        plan.shots.addAll(Arrays.asList(shots));
        for (int v = 1; v < volleys; v++) plan.pickOptions.add(chosen[v]);
        return plan;
    }

    /** The best plan using only these pickups, in any order and any count. */
    static Plan best(String name, boolean partnerSafe, Pick... allowed) {
        Plan best = solve(new ArrayList<>(), partnerSafe);
        List<List<Pick>> orders = new ArrayList<>();
        permute(new ArrayList<>(), Arrays.asList(allowed), orders);
        for (List<Pick> o : orders) {
            Plan p = solve(o, partnerSafe);
            if (p != null && (best == null || p.points > best.points || p.points == best.points && p.time < best.time)) best = p;
        }
        if (best != null) best.name = name;
        return best;
    }

    static void permute(List<Pick> cur, List<Pick> pool, List<List<Pick>> out) {
        if (!cur.isEmpty()) out.add(new ArrayList<>(cur));
        if (cur.size() == MAX_PICKS) return;
        for (Pick p : pool) {
            if (cur.contains(p) && p != Pick.SPILL) continue; // a spill follows every tip; the others run dry
            cur.add(p);
            permute(cur, pool, out);
            cur.remove(cur.size() - 1);
        }
    }

    static String describe(Plan p) {
        if (p == null) return "  no plan fits";
        StringBuilder b = new StringBuilder();
        b.append(String.format(Locale.US, "== %s (%s): %d pts, %.1f s%n", p.name, p.partnerSafe ? "partner-safe" : "full field", p.points, p.time));
        b.append("  start ").append(p.start).append('\n');
        for (int v = 0; v < p.shots.size(); v++) {
            if (v > 0) {
                Option o = p.pickOptions.get(v - 1);
                b.append("  ").append(p.picks.get(v - 1)).append(" entry ").append(o.entry);
                if (o.exit != o.entry) b.append(" exit ").append(o.exit);
                b.append('\n');
            }
            b.append("  shoot ").append(v + 1).append(" at ").append(p.shots.get(v)).append(v % 2 == 0 ? "  -> +x cell" : "  -> -x cell").append('\n');
        }
        b.append("  park ").append(p.park == null ? "none (no time)" : p.park.toString()).append('\n');
        return b.toString();
    }

    /** Machine-readable plan for the auto generator: poses, the corners of every leg, planned times. */
    static String emit(String key, Plan p) {
        StringBuilder b = new StringBuilder();
        b.append(String.format(Locale.US, "PLAN %s %s %d %.2f%n", key, p.partnerSafe ? "safe" : "full", p.points, p.time));
        b.append("START ").append(xyh(p.start)).append('\n');
        double t = 0;
        P at = p.start;
        for (int v = 0; v < p.shots.size(); v++) {
            P shot = p.shots.get(v);
            if (v == 0) {
                b.append("LEG ").append(corners(at, shot)).append('\n');
                t = Math.max(drive(at, shot) + AIM_S, SPINUP_S) + VOLLEY_S;
            } else {
                Option o = p.pickOptions.get(v - 1);
                Pick k = p.picks.get(v - 1);
                b.append(String.format(Locale.US, "PICK %s %s %s %.2f%n", k, xyh(o.entry), xyh(o.exit), o.pickTime));
                b.append("LEG ").append(corners(at, o.entry)).append('\n');
                t += drive(at, o.entry) + o.pickTime;
                b.append("LEG ").append(corners(o.exit, shot)).append('\n');
                t += drive(o.exit, shot) + AIM_S + VOLLEY_S;
            }
            int side = v % 2 == 0 ? 1 : -1;
            P park = p.park != null ? p.park : parks()[0];
            // Latest time this volley may end and still leave room for the rest of the plan; past it, park.
            b.append(String.format(Locale.US, "SHOT %s %d %.2f %.2f%n", xyh(shot), side, t, t + (BUDGET_S - p.time)));
            b.append("PARKLEG ").append(corners(shot, park)).append(' ').append(xyh(park)).append('\n');
            at = shot;
        }
        b.append("PARK ").append(p.park == null ? "none" : xyh(p.park)).append('\n');
        return b.toString();
    }

    static String xyh(P p) { return String.format(Locale.US, "%.1f,%.1f,%.0f", p.x, p.y, Math.toDegrees(p.h)); }

    static String corners(P a, P b) {
        StringBuilder s = new StringBuilder();
        for (double[] c : waypoints(a, b)) s.append(String.format(Locale.US, "%.1f,%.1f;", c[0], c[1]));
        return s.length() == 0 ? "-" : s.toString();
    }

    /** Strategy key -> {display name}; one generated auto per key per alliance (RedPlanned<key>, BluePlanned<key>). */
    static final String[][] STRATEGIES = {{"ShootPark", "Preloads only"}, {"Garden", "Garden"}, {"Flower", "Flower"}, {"Spill", "Spill"}, {"Max", "Max"}};

    static Pick[] allowed(String key) {
        switch (key) {
            case "ShootPark": return new Pick[0];
            case "Garden": return new Pick[]{Pick.GARDEN};
            case "Flower": return new Pick[]{Pick.FLOWER_WALL, Pick.FLOWER_REAR};
            case "Spill": return new Pick[]{Pick.SPILL};
            default: return Pick.values();
        }
    }

    public static void main(String[] args) {
        boolean machine = args.length > 0 && args[0].equals("emit");
        for (boolean safe : new boolean[]{false, true}) {
            for (String[] st : STRATEGIES) {
                Plan p = best(st[1], safe, allowed(st[0]));
                System.out.print(machine ? emit(st[0], p) : describe(p));
            }
        }
    }
}
