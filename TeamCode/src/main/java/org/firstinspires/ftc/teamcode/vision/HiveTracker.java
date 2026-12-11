package org.firstinspires.ftc.teamcode.vision;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;

import java.util.List;

/**
 * Which cell of our alliance's HIVE is up, from the AprilTags on the cells' bottom faces (§9.9).
 *
 * The hive is a two-position seesaw pivoting 43.95 in above the tiles, so the up cell's tags read
 * above the pivot and the down cell's below it. Both cells in view: the higher one is up. One cell:
 * compare it with SPLIT_Z_IN. Side: +1 = the audience-side cell (+x), -1 = the far-side cell (-x).
 *
 * A new up side has to hold for SETTLE_MS before it counts; until then tipping() is true and the
 * shooter holds fire (G417: launching into a moving hive is the only illegal way to move it).
 */
@Config
public class HiveTracker {
    /** Tag height (in) splitting up from down: the pivot axis. Check it with the Arducam AprilTag Test's "height". */
    public static double SPLIT_Z_IN = 43.95;
    public static long SETTLE_MS = 400;
    public static double SPLIT_MARGIN_IN = 1.5;
    public static double MAX_TAG_FROM_HIVE_IN = 36;

    private final ArducamAprilTags cam; // null in tests
    private final boolean red;
    private final boolean checkField;
    private int up = 0, candidate = 0, tips = 0;
    private long candidateSince = 0, lastSeenMs = -1;

    public HiveTracker(ArducamAprilTags cam, boolean red) {
        this(cam, red, true);
    }

    public HiveTracker(ArducamAprilTags cam, boolean red, boolean checkField) {
        this.cam = cam;
        this.red = red;
        this.checkField = checkField;
    }

    /** Once per loop. */
    public void update() {
        if (cam != null) observe(cam.update(), System.currentTimeMillis());
        TelemetryUtil.packet.put("Hive : up cell", describe());
        TelemetryUtil.packet.put("Hive : tipping", tipping());
        TelemetryUtil.packet.put("Hive : tips seen", tips);
    }

    public void observe(List<ArducamAprilTags.Tag> tags, long nowMs) {
        double audZ = 0, farZ = 0;
        int aud = 0, far = 0;
        double hiveY = red ? -BiobuzzField.HIVE_PIVOT_Y : BiobuzzField.HIVE_PIVOT_Y;
        for (ArducamAprilTags.Tag t : tags) {
            if (checkField && t.field != null && Math.hypot(t.field.x, t.field.y - hiveY) > MAX_TAG_FROM_HIVE_IN) continue;
            if (t.group.startsWith(red ? "RED" : "BLUE")) {
                if (t.group.endsWith("AUDIENCE")) { audZ += t.robotZ; aud++; } else { farZ += t.robotZ; far++; }
            }
        }
        int seen;
        if (aud > 0 && far > 0) seen = audZ / aud > farZ / far ? 1 : -1;
        else if (aud > 0) seen = vote(audZ / aud, 1);
        else if (far > 0) seen = vote(farZ / far, -1);
        else return; // nothing of ours in view: keep what we knew
        if (seen == 0) return;
        lastSeenMs = nowMs;

        if (seen == up) { candidate = 0; return; }
        if (seen != candidate) { candidate = seen; candidateSince = nowMs; }
        if (nowMs - candidateSince >= SETTLE_MS) {
            if (up != 0) tips++;
            up = seen;
            candidate = 0;
        }
    }

    private static int vote(double z, int side) {
        if (z > SPLIT_Z_IN + SPLIT_MARGIN_IN) return side;
        if (z < SPLIT_Z_IN - SPLIT_MARGIN_IN) return -side;
        return 0;
    }

    /** +1 audience-side cell up, -1 far-side cell up, 0 not seen yet. */
    public int upSide() { return up; }

    /** The hive was seen flipping and hasn't settled yet: don't launch. */
    public boolean tipping() { return candidate != 0 && up != 0; }

    /** Flips seen since this tracker started. */
    public int tipCount() { return tips; }

    /** Our hive's tags were in view within the last ms: a tip count of 0 then really means no tip. */
    public boolean seenWithin(long ms) { return lastSeenMs >= 0 && System.currentTimeMillis() - lastSeenMs <= ms; }

    public String describe() {
        return (up > 0 ? "audience (+x)" : up < 0 ? "far (-x)" : "unknown") + (tipping() ? ", TIPPING" : "");
    }
}
