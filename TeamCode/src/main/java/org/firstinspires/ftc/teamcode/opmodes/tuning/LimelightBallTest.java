package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.vision.BallClusterer;
import org.firstinspires.ftc.teamcode.vision.BallDetection;
import org.firstinspires.ftc.teamcode.vision.GroundProjection;
import org.firstinspires.ftc.teamcode.utils.Vector2;

import static org.firstinspires.ftc.teamcode.vision.BallDetection.*;

/**
 * Limelight ball check + mount calibration. Dashboard field view: tracked balls as circles (filled once
 * confirmed, yellow POLLEN / red / blue NECTAR), the chosen cluster ringed in cyan. Drive with gamepad1.
 *
 * Mount numbers are BallDetection.CAM_* (from the robot's centre of rotation, the point odometry tracks):
 *  1. Tape-measure CAM_FORWARD / CAM_LEFT / CAM_HEIGHT to the lens.
 *  2. One ball dead ahead on the robot's centreline, MEASURE_DIST_IN from the robot centre. Telemetry shows
 *     the CAM_PITCH_DOWN and CAM_YAW that would put it exactly there: copy them into BallDetection.
 *     Same ball: copy "Fit BOX_SCALE" (the net's box size vs the real ball) into BallDetection.BOX_SCALE.
 *     Then "floor" and "size" ranges should agree at any distance; "fused" is their blend.
 *  3. Drive and spin near still balls. Circles that stay put = good mount. Sliding toward/away as you
 *     drive at them: pitch or height. Swinging sideways as you spin in place: forward / left / yaw.
 */
@Config
@TeleOp(name = "Limelight Ball Test", group = "test")
public class LimelightBallTest extends LinearOpMode {
    /** Where the robot pretends to start (red half, clear of the hive). Balls count only ahead and within
     *  ~15 in either side of the robot's centreline: further left would be the hive's keep-out. */
    public static double TEST_X = -40, TEST_Y = -55;
    /** Robot centre to the calibration ball's centre, straight ahead (in). */
    public static double MEASURE_DIST_IN = 36;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Globals.isRed = true; // TEST_X / TEST_Y are on red's half; the chase filter keeps to our half
        Robot robot = new Robot(hardwareMap);
        robot.balls = new BallDetection(hardwareMap); // no Globals.USE_VISION flip: it would stick for later OpModes
        robot.balls.start();
        robot.drivetrain.setPoseEstimate(new Pose2d(TEST_X, TEST_Y, 0)); // as if on red's half, below the hive, facing +x

        while (opModeInInit() || opModeIsActive()) {
            if (opModeIsActive()) robot.drivetrain.drive(gamepad1);
            robot.update();
            show(robot);
            telemetry.update();
        }
        robot.balls.stop();
    }

    private void show(Robot robot) {
        telemetry.addData("Limelight connected", robot.balls.getLimelight().isConnected());
        telemetry.addData("Tracked balls", robot.balls.getTrackedBalls().size());
        BallClusterer.Target t = robot.balls.getTarget();
        if (t != null) telemetry.addData("Best cluster", "%d balls at (%.1f, %.1f)", t.cluster.balls.size(), t.cluster.centroid.x, t.cluster.centroid.y);

        LLResult r = robot.balls.getLimelight().getLatestResult();
        if (r == null || !r.isValid()) { telemetry.addLine("No valid Limelight result"); return; }
        int n = 0;
        for (LLResultTypes.DetectorResult d : r.getDetectorResults()) {
            if (n++ >= 4) break;
            BallClusterer.Type type = BallDetection.classify(d.getClassName());
            double radius = type == BallClusterer.Type.POLLEN ? POLLEN_RADIUS : NECTAR_RADIUS;
            double tx = d.getTargetXDegrees(), ty = d.getTargetYDegrees();
            Vector2 rel = GroundProjection.toRobotFrame(tx, ty, CAM_FORWARD, CAM_LEFT, CAM_HEIGHT,
                    CAM_PITCH_DOWN, CAM_YAW, radius, MAX_RANGE);
            telemetry.addData("Det " + n, "%s %.2f  tx %.1f ty %.1f  -> fwd %s left %s", d.getClassName(), d.getConfidence(),
                    tx, ty, rel == null ? "-" : String.format("%.1f", rel.x), rel == null ? "-" : String.format("%.1f", rel.y));
            // Both depth cues as range from the lens: they should agree; "fused" is what the tracker gets.
            double a = BallDetection.angularDiameter(d.getTargetCorners());
            double sizeRange = GroundProjection.rangeFromSize(a, CAM_HEIGHT, radius);
            Vector2 fused = rel == null ? null : BallDetection.fuseSize(rel, d.getTargetCorners(), radius);
            telemetry.addData("Det " + n + " range", "floor %s  size %s  fused %s",
                    rel == null ? "-" : String.format("%.1f", Math.hypot(rel.x - CAM_FORWARD, rel.y - CAM_LEFT)),
                    Double.isNaN(sizeRange) ? "- (box clipped/merged)" : String.format("%.1f", sizeRange),
                    fused == null ? "-" : String.format("%.1f", Math.hypot(fused.x - CAM_FORWARD, fused.y - CAM_LEFT)));
            if (n == 1) {
                // Same ball: the box scale that makes its size match MEASURE_DIST_IN.
                double trueA = 2 * Math.asin(radius / Math.hypot(MEASURE_DIST_IN - CAM_FORWARD, CAM_HEIGHT - radius));
                telemetry.addData("Fit BOX_SCALE (same ball)", Double.isNaN(a) ? "- (box clipped/merged)" : String.format("%.3f", a * BOX_SCALE / trueA));
                // Ball dead ahead at MEASURE_DIST_IN: the mount angles that reproduce this tx / ty.
                double[] fit = GroundProjection.fitPitchYaw(tx, ty, CAM_FORWARD, CAM_LEFT, CAM_HEIGHT, radius, MEASURE_DIST_IN, 0);
                telemetry.addData("Fit (ball ahead at " + MEASURE_DIST_IN + " in)", fit == null ? "no fit: is the ball below the lens?"
                        : String.format("CAM_PITCH_DOWN %.1f  CAM_YAW %.1f", fit[0], fit[1]));
            }
        }
    }
}
