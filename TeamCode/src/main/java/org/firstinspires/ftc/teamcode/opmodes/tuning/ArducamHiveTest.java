package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.vision.ArducamAprilTags;
import org.firstinspires.ftc.teamcode.vision.HiveTracker;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@Config
@TeleOp(name = "Arducam Hive Test", group = "test")
public class ArducamHiveTest extends LinearOpMode {
    public static long HOLD_MS = 500;

    private ArducamAprilTags cam;
    private final HiveTracker redHive = new HiveTracker(null, true, false);
    private final HiveTracker blueHive = new HiveTracker(null, false, false);
    private List<ArducamAprilTags.Tag> shown = new ArrayList<>();
    private long lastSeenMs = -1;
    private int framesWithTags = 0;

    private static class Cell {
        int n = 0;
        double z = 0;
        StringBuilder ids = new StringBuilder();
    }

    @Override
    public void runOpMode() {
        TelemetryUtil.setup();
        cam = new ArducamAprilTags(hardwareMap);

        while (opModeInInit()) {
            step();
        }
        while (opModeIsActive()) {
            step();
        }
        cam.close();
    }

    private void step() {
        long now = System.currentTimeMillis();
        List<ArducamAprilTags.Tag> fresh = cam.update();
        if (!fresh.isEmpty()) {
            shown = new ArrayList<>(fresh);
            lastSeenMs = now;
            framesWithTags++;
        } else if (lastSeenMs < 0 || now - lastSeenMs > HOLD_MS) {
            shown = new ArrayList<>();
        }
        redHive.observe(fresh, now);
        blueHive.observe(fresh, now);

        telemetry.addData("camera", cam.portal.getCameraState());
        telemetry.addData("fps", "%.1f", cam.portal.getFps());
        telemetry.addData("tags in view", shown.size());
        telemetry.addData("last tag seen", lastSeenMs < 0 ? "never" : (now - lastSeenMs) + " ms ago");
        telemetry.addData("frames with tags", framesWithTags);
        telemetry.addLine("");

        hive("RED HIVE", "RED", redHive);
        telemetry.addLine("");
        hive("BLUE HIVE", "BLUE", blueHive);
        telemetry.addLine("");

        telemetry.addLine("TAGS");
        if (shown.isEmpty()) telemetry.addLine("  none");
        for (ArducamAprilTags.Tag t : shown) {
            telemetry.addLine(String.format(Locale.US,
                    "  ID %d  %s | height %.1f in  range %.1f in  bearing %.0f deg  margin %.0f",
                    t.id, cellName(t.group), t.robotZ, t.ftcPose.range,
                    Math.toDegrees(t.ftcPose.bearing), t.decisionMargin));
        }
        telemetry.addData("pivot height (in)", HiveTracker.SPLIT_Z_IN);

        TelemetryUtil.sendTelemetry();
        telemetry.update();
    }

    private void hive(String title, String color, HiveTracker tracker) {
        Cell aud = cell(color + "_AUDIENCE");
        Cell far = cell(color + "_FAR");
        String audState, farState;
        if (aud.n > 0 && far.n > 0) {
            boolean audUp = aud.z / aud.n > far.z / far.n;
            audState = audUp ? "UP" : "DOWN";
            farState = audUp ? "DOWN" : "UP";
        } else {
            audState = aud.n > 0 ? byHeight(aud.z / aud.n) : "not seen";
            farState = far.n > 0 ? byHeight(far.z / far.n) : "not seen";
            if (aud.n > 0 && audState.equals("UP")) farState = "DOWN (not seen, other cell is up)";
            if (aud.n > 0 && audState.equals("DOWN")) farState = "UP (not seen, other cell is down)";
            if (far.n > 0 && farState.equals("UP")) audState = "DOWN (not seen, other cell is up)";
            if (far.n > 0 && farState.equals("DOWN")) audState = "UP (not seen, other cell is down)";
        }

        telemetry.addLine(title + ": " + (aud.n + far.n == 0 ? "not in view" : "IN VIEW"));
        telemetry.addLine("  audience cell (IDs " + (color.equals("RED") ? "34-37" : "38-41") + "): "
                + audState + details(aud));
        telemetry.addLine("  far cell (IDs " + (color.equals("RED") ? "30-33" : "42-45") + "): "
                + farState + details(far));
        telemetry.addLine("  settled up cell: " + tracker.describe() + ", flips seen " + tracker.tipCount());
    }

    private Cell cell(String group) {
        Cell c = new Cell();
        for (ArducamAprilTags.Tag t : shown) {
            if (!t.group.equals(group)) continue;
            c.n++;
            c.z += t.robotZ;
            if (c.ids.length() > 0) c.ids.append(", ");
            c.ids.append(t.id);
        }
        return c;
    }

    private static String details(Cell c) {
        if (c.n == 0) return "";
        return String.format(Locale.US, " | tags %s | height %.1f in", c.ids, c.z / c.n);
    }

    private static String byHeight(double z) {
        if (z > HiveTracker.SPLIT_Z_IN + HiveTracker.SPLIT_MARGIN_IN) return "UP";
        if (z < HiveTracker.SPLIT_Z_IN - HiveTracker.SPLIT_MARGIN_IN) return "DOWN";
        return "can't tell (right at pivot height)";
    }

    private static String cellName(String group) {
        switch (group) {
            case "RED_AUDIENCE": return "red hive, audience cell";
            case "RED_FAR": return "red hive, far cell";
            case "BLUE_AUDIENCE": return "blue hive, audience cell";
            case "BLUE_FAR": return "blue hive, far cell";
            default: return "not a hive tag";
        }
    }
}
