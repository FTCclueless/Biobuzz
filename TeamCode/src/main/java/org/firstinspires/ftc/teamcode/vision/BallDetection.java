package org.firstinspires.ftc.teamcode.vision;

import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_GLOBAL_VELOCITY;
import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_POSITION;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.Vector2;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Limelight 3A neural detector -> field positions of POLLEN / NECTAR -> best cluster to drive to.
 *
 * Limelight setup (web UI at http://172.29.0.1:5801):
 *  - Pipeline type: Neural Detector, in slot PIPELINE. Upload TeamCode/limelight/replitedet-s0p5/
 *    (.tflite + labels.txt); full steps in that folder's README.
 *  - Labels must contain "pollen" / "yellow", "red", or "blue" (case-insensitive). See classify().
 *  - Low exposure (motion blur kills detections while driving), confidence 0.45.
 *
 * Every value here is live-tunable from Dashboard -> BallDetection.
 */
@Config
public class BallDetection {
    public static String LIMELIGHT_NAME = "limelight";
    public static int PIPELINE = 0;
    public static int POLL_RATE_HZ = 100;

    // Camera mount. MEASURE these; the distance estimate is only as good as height + pitch.
    public static double CAM_FORWARD = 8.9;      // in, lens forward of robot center (measured)
    public static double CAM_LEFT = 0.0;         // in, lens left of robot center
    public static double CAM_HEIGHT = 13.78;      // in, lens above the floor
    public static double CAM_PITCH_DOWN = 23.0;  // deg, tilt toward the floor
    public static double CAM_YAW = 0.0;          // deg, CCW from robot forward (180 if facing backwards)

    public static double POLLEN_RADIUS = 1.4;    // §9.8: 2.8 in diameter
    public static double NECTAR_RADIUS = 1.8;    // §9.8: 3.6 in diameter
    public static double MAX_RANGE = 90.0;       // in. Beyond this the ty->distance math is noise

    // Second depth cue: the box's size (balls have a known diameter). See GroundProjection.fuseSizeRange.
    public static boolean USE_SIZE_DEPTH = true;
    /** Image the corners are reported in, and the Limelight 3A's field of view (spec ~54.5 x 42 deg). */
    public static double LL_IMAGE_W = 640, LL_IMAGE_H = 480, LL_HFOV_DEG = 54.5, LL_VFOV_DEG = 42.0;
    /** Box width / true ball width (the net's boxes may run big or small). LimelightBallTest shows the fit. */
    public static double BOX_SCALE = 1.0;
    /** 1-sigma errors: camera pitch (calibration + flex + ty jitter), and box width in pixels. */
    public static double PITCH_SIGMA_DEG = 0.75, BOX_SIGMA_PX = 2.0;
    /** Boxes further from square than this are merged / hidden balls; within EDGE_PX of the border, clipped. */
    public static double MAX_BOX_ASPECT = 1.3, EDGE_PX = 3;

    public static double MIN_CONFIDENCE = 0.45; // RepLiteDet-S0.5's best-F1 threshold
    public static double MAX_STALENESS_MS = 100;
    public static boolean LATENCY_COMPENSATION = true;

    // Tracker
    public static double MERGE_DIST = 3.0;
    public static int MIN_HITS = 2;
    /** Detections this confident skip MIN_HITS and count on their first frame (> 1 = off). */
    public static double INSTANT_CONFIDENCE = 0.7;
    public static long TRACK_TIMEOUT_MS = 1500;

    // Clustering (see BallClusterer for what each does)
    public static double LINK_DIST = 7.0;
    public static double NECTAR_WEIGHT = 1.0;
    public static boolean COLLECT_NECTAR = true;
    public static double DISTANCE_PENALTY = 0.01;
    public static double SWITCH_MARGIN = 0.75;
    public static double APPROACH_STANDOFF = 14.0;
    /** Chase only on our half, keeping the robot's centre this far (in) off the HIVE frame / the centre line. */
    public static double HIVE_CLEARANCE = 14.0, CENTER_LINE_CLEARANCE = 9.0;

    public static boolean DRAW = true;

    private final Limelight3A limelight;
    private final BallTracker tracker = new BallTracker();
    private final BallClusterer clusterer = new BallClusterer();
    private final List<BallClusterer.Ball> frame = new ArrayList<>();
    private int lastPipeline = -1;
    private long lastResultTimestamp = -1;
    private BallClusterer.Target target = null;

    public BallDetection(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, LIMELIGHT_NAME);
        limelight.setPollRateHz(POLL_RATE_HZ);
        setPipeline();
    }

    public void start() { limelight.start(); }

    public void stop() { limelight.stop(); }

    private void setPipeline() {
        if (PIPELINE != lastPipeline) {
            limelight.pipelineSwitch(PIPELINE);
            lastPipeline = PIPELINE;
        }
    }

    private void applyParams() {
        tracker.mergeDist = MERGE_DIST;
        tracker.minHits = MIN_HITS;
        tracker.instantConfidence = INSTANT_CONFIDENCE;
        tracker.timeoutMs = TRACK_TIMEOUT_MS;
        clusterer.linkDist = LINK_DIST;
        clusterer.nectarWeight = NECTAR_WEIGHT;
        clusterer.collectNectar = COLLECT_NECTAR;
        clusterer.distancePenalty = DISTANCE_PENALTY;
        clusterer.switchMargin = SWITCH_MARGIN;
        clusterer.approachStandoff = APPROACH_STANDOFF;
        clusterer.isRed = Globals.isRed;
        clusterer.hiveClearance = HIVE_CLEARANCE;
        clusterer.centerLineClearance = CENTER_LINE_CLEARANCE;
        clusterer.sweepPast = ClusterChaser.SWEEP_PAST;
    }

    /** Map a model label to a ball type. Returns null for labels we don't use. */
    public static BallClusterer.Type classify(String label) {
        if (label == null) return null;
        String l = label.toLowerCase(Locale.US);
        if (l.contains("pollen") || l.contains("yellow")) return BallClusterer.Type.POLLEN;
        if (l.contains("red")) return BallClusterer.Type.RED_NECTAR;
        if (l.contains("blue")) return BallClusterer.Type.BLUE_NECTAR;
        return null;
    }

    /** Call once per loop, after the drivetrain has updated ROBOT_POSITION. */
    public void update() {
        applyParams();
        setPipeline();
        long now = System.currentTimeMillis();
        frame.clear();

        LLResult result = limelight.getLatestResult();
        boolean fresh = result != null && result.isValid()
                && result.getStaleness() < MAX_STALENESS_MS
                && result.getControlHubTimeStamp() != lastResultTimestamp;

        if (fresh) {
            lastResultTimestamp = result.getControlHubTimeStamp();

            // Where the robot was when the frame was captured, not where it is now.
            Pose2d pose = ROBOT_POSITION;
            if (LATENCY_COMPENSATION) {
                double latency = (result.getCaptureLatency() + result.getTargetingLatency() + result.getStaleness()) / 1000.0;
                Pose2d v = ROBOT_GLOBAL_VELOCITY;
                pose = new Pose2d(pose.x - v.x * latency, pose.y - v.y * latency, pose.heading - v.heading * latency);
            }

            for (LLResultTypes.DetectorResult d : result.getDetectorResults()) {
                if (d.getConfidence() < MIN_CONFIDENCE) continue;
                BallClusterer.Type type = classify(d.getClassName());
                if (type == null) continue;
                double tx = d.getTargetXDegrees(), ty = d.getTargetYDegrees();
                if (Double.isNaN(tx) || Double.isNaN(ty)) continue;

                double radius = type == BallClusterer.Type.POLLEN ? POLLEN_RADIUS : NECTAR_RADIUS;
                Vector2 rel = GroundProjection.toRobotFrame(tx, ty, CAM_FORWARD, CAM_LEFT, CAM_HEIGHT,
                        CAM_PITCH_DOWN, CAM_YAW, radius, MAX_RANGE);
                if (rel == null) continue;
                if (USE_SIZE_DEPTH) rel = fuseSize(rel, d.getTargetCorners(), radius);
                frame.add(new BallClusterer.Ball(
                        GroundProjection.robotToField(rel, pose.x, pose.y, pose.heading), type, d.getConfidence()));
            }
            tracker.update(frame, now);
        } else {
            tracker.prune(now);
        }

        target = clusterer.target(tracker.confirmed(), ROBOT_POSITION.toVec2());
        telemetry(fresh);
    }

    /** The ground-plane point blended with the box-size range (unchanged if the box can't be trusted). */
    public static Vector2 fuseSize(Vector2 ground, List<List<Double>> corners, double radius) {
        double a = angularDiameter(corners);
        double sizeRange = GroundProjection.rangeFromSize(a, CAM_HEIGHT, radius);
        double fx = LL_IMAGE_W / 2 / Math.tan(Math.toRadians(LL_HFOV_DEG) / 2);
        return GroundProjection.fuseSizeRange(ground, CAM_FORWARD, CAM_LEFT, CAM_HEIGHT, radius, sizeRange,
                Math.toRadians(PITCH_SIGMA_DEG), BOX_SIGMA_PX / fx);
    }

    /** The ball's angular diameter (rad) from its box corners (pixels), or NaN if the box is clipped or not square. */
    public static double angularDiameter(List<List<Double>> corners) {
        if (corners == null || corners.size() < 2) return Double.NaN;
        double x0 = Double.MAX_VALUE, x1 = -Double.MAX_VALUE, y0 = Double.MAX_VALUE, y1 = -Double.MAX_VALUE;
        for (List<Double> c : corners) {
            if (c == null || c.size() < 2) return Double.NaN;
            x0 = Math.min(x0, c.get(0)); x1 = Math.max(x1, c.get(0));
            y0 = Math.min(y0, c.get(1)); y1 = Math.max(y1, c.get(1));
        }
        double w = x1 - x0, h = y1 - y0;
        if (w <= 0 || h <= 0 || w / h > MAX_BOX_ASPECT || h / w > MAX_BOX_ASPECT) return Double.NaN;
        if (x0 < EDGE_PX || y0 < EDGE_PX || x1 > LL_IMAGE_W - EDGE_PX || y1 > LL_IMAGE_H - EDGE_PX) return Double.NaN;
        double cx = LL_IMAGE_W / 2, cy = LL_IMAGE_H / 2;
        double fx = cx / Math.tan(Math.toRadians(LL_HFOV_DEG) / 2), fy = cy / Math.tan(Math.toRadians(LL_VFOV_DEG) / 2);
        double ax = Math.atan((x1 - cx) / fx) - Math.atan((x0 - cx) / fx);
        double ay = Math.atan((y1 - cy) / fy) - Math.atan((y0 - cy) / fy);
        return (ax + ay) / 2 / BOX_SCALE;
    }

    private void telemetry(boolean fresh) {
        TelemetryUtil.packet.put("Balls : limelight connected", limelight.isConnected());
        TelemetryUtil.packet.put("Balls : fresh frame", fresh);
        TelemetryUtil.packet.put("Balls : this frame", frame.size());
        TelemetryUtil.packet.put("Balls : tracked", tracker.confirmed().size());
        if (target != null) {
            TelemetryUtil.packet.put("Balls : target size", target.cluster.balls.size());
            TelemetryUtil.packet.put("Balls : target x", target.cluster.centroid.x);
            TelemetryUtil.packet.put("Balls : target y", target.cluster.centroid.y);
        } else {
            TelemetryUtil.packet.put("Balls : target size", 0);
        }
        if (!DRAW) return;

        Canvas c = TelemetryUtil.packet.fieldOverlay();
        c.setStrokeWidth(1);
        for (BallTracker.Track t : tracker.allTracks()) {
            String color = t.type == BallClusterer.Type.POLLEN ? "#FFC400"
                    : t.type == BallClusterer.Type.RED_NECTAR ? "#E53935" : "#1E88E5";
            c.setStroke(color);
            double r = t.type == BallClusterer.Type.POLLEN ? POLLEN_RADIUS : NECTAR_RADIUS;
            if (t.hits >= MIN_HITS) { c.setFill(color); c.fillCircle(t.pos.x, t.pos.y, r); }
            else c.strokeCircle(t.pos.x, t.pos.y, r);
        }
        if (target != null) {
            c.setStroke("#00E5FF");
            c.setStrokeWidth(2);
            c.strokeCircle(target.cluster.centroid.x, target.cluster.centroid.y, target.cluster.radius + 3);
            c.strokeLine(target.approach.x, target.approach.y, target.cluster.centroid.x, target.cluster.centroid.y);
        }
    }

    /** Best cluster + approach pose, or null if no allowed balls are tracked. */
    public BallClusterer.Target getTarget() { return target; }

    /** Approach pose of the best cluster, or null. */
    public Pose2d getTargetPose() {
        return target == null ? null : new Pose2d(target.approach, target.heading);
    }

    public List<BallClusterer.Ball> getTrackedBalls() { return tracker.confirmed(); }

    /** After driving through a cluster, forget it so we pick the next one. */
    public void markCollected(Vector2 center, double radius) {
        tracker.clearAround(center, radius);
        clusterer.reset();
        target = null;
    }

    public Limelight3A getLimelight() { return limelight; }
}
