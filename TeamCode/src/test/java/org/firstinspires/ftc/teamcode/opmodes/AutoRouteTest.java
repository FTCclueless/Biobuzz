package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.io.File;
import java.nio.charset.StandardCharsets;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * The planned autos: every route re-checked against the rules on its own (not trusting the search),
 * and every generated RedPlanned / BluePlanned file still matching what the planner says today.
 */
public class AutoRouteTest {
    private static final String OPMODES = "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/opmodes/";

    private static List<AutoPlanner.Plan> plans() {
        List<AutoPlanner.Plan> out = new ArrayList<>();
        for (boolean safe : new boolean[]{false, true}) {
            for (String[] st : AutoPlanner.STRATEGIES) {
                AutoPlanner.Plan p = AutoPlanner.best(st[0], safe, AutoPlanner.allowed(st[0]));
                assertNotNull(st[0] + (safe ? " safe" : " full"), p);
                out.add(p);
            }
        }
        return out;
    }

    /** Every pose the robot drives through, in order: start, shots, pickup ends, park. */
    private static List<AutoPlanner.P> poses(AutoPlanner.Plan p) {
        List<AutoPlanner.P> out = new ArrayList<>();
        out.add(p.start);
        for (int v = 0; v < p.shots.size(); v++) {
            if (v > 0) {
                out.add(p.pickOptions.get(v - 1).entry);
                out.add(p.pickOptions.get(v - 1).exit);
            }
            out.add(p.shots.get(v));
        }
        if (p.park != null) out.add(p.park);
        return out;
    }

    @Test
    public void routesAreLegalReachableAndFitTheBudget() {
        for (AutoPlanner.Plan p : plans()) {
            String tag = p.name + (p.partnerSafe ? " safe" : " full");
            assertTrue(tag + " start breaks G304: " + p.start, AutoPlanner.legalStart(p.start, p.partnerSafe));
            assertTrue(tag + " takes " + p.time + " s", p.time <= AutoPlanner.BUDGET_S);
            assertNotNull(tag + " doesn't park", p.park);
            for (int v = 0; v < p.shots.size(); v++) {
                AutoPlanner.P s = p.shots.get(v);
                for (int side : new int[]{1, -1}) { // the hive can be either way up when we get there
                    assertTrue(tag + " shot " + s + " out of range of cell " + side, AutoPlanner.inRange(s.x, s.y, side));
                    assertTrue(tag + " shot " + s + " outside the turret window for cell " + side, AutoPlanner.turretReaches(s, side));
                }
                assertTrue(tag + " shot " + s + " off our half", AutoPlanner.inField(s.x, s.y));
                if (p.partnerSafe) assertTrue(tag + " shot " + s + " on the partner's half", s.x >= AutoPlanner.LANE_X - 1e-6);
            }
            if (p.partnerSafe) {
                for (AutoPlanner.Option o : p.pickOptions) assertTrue(tag + " pickup on the partner's half", o.entry.x >= 0 && o.exit.x >= 0);
            }
            // The autos drive straight lines from pose to pose: none may clip the hive frame.
            List<AutoPlanner.P> ps = poses(p);
            for (int i = 1; i < ps.size(); i++) {
                AutoPlanner.P a = ps.get(i - 1), b = ps.get(i);
                assertFalse(tag + " leg " + a + " -> " + b + " hits the hive", AutoPlanner.hits(a.x, a.y, b.x, b.y));
            }
        }
    }

    @Test
    public void generatedAutosMatchThePlanner() throws Exception {
        for (AutoPlanner.Plan p : plans()) {
            for (boolean red : new boolean[]{true, false}) {
                String cls = (red ? "Red" : "Blue") + "Planned" + p.name;
                File f = new File(OPMODES + cls + ".java");
                if (!f.exists()) f = new File(OPMODES.substring("TeamCode/".length()) + cls + ".java"); // gradle runs in TeamCode/
                String src = new String(Files.readAllBytes(f.toPath()), StandardCharsets.UTF_8);
                for (AutoPlanner.P q : poses(p)) {
                    String lit = literal(q, red);
                    assertTrue(cls + " is missing " + lit + ": rerun AutoPlanner emit and gen_autos.py", src.contains(lit));
                }
            }
        }
    }

    /** How gen_autos.py writes a pose; blue is red turned 180 deg about the field centre. */
    private static String literal(AutoPlanner.P q, boolean red) {
        double x = red ? q.x : -q.x, y = red ? q.y : -q.y, h = Math.toDegrees(q.h) + (red ? 0 : 180);
        h = Math.round(h);
        if (h > 180) h -= 360;
        return String.format(Locale.US, "p(%.1f, %.1f, %.0f)", x + 0.0, y + 0.0, h);
    }
}
