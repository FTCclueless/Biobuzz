package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.vision.BallClusterer;
import org.firstinspires.ftc.teamcode.vision.BallDetection;
import org.firstinspires.ftc.teamcode.vision.ClusterChaser;

/**
 * Drive-to-balls-and-intake check (Limelight + ClusterChaser). Run LimelightBallTest first: a bad mount
 * makes this stop short or overshoot.
 *
 * gamepad1: sticks drive. A = drive at the best cluster facing it, intake on, sweep through it
 * (CHASE_CLUSTERS times). B = abort the chase. The intake stops after each chase.
 * Turning/approach/sweep tuning is ClusterChaser.*, clustering is BallDetection.*.
 */
@Config
@TeleOp(name = "Ball Chase Test", group = "test")
public class BallChaseTest extends LinearOpMode {
    /** Where the robot pretends to start (red half, clear of the hive). Balls count only ahead and within
     *  ~15 in either side of the robot's centreline: further left would be the hive's keep-out. */
    public static double TEST_X = -40, TEST_Y = -55;
    public static int CHASE_CLUSTERS = 1;
    public static long BUDGET_MS = 8000;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Globals.isRed = true; // TEST_X / TEST_Y are on red's half; the chase filter keeps to our half
        Robot robot = new Robot(hardwareMap);
        robot.setStopChecker(this::isStopRequested);
        robot.balls = new BallDetection(hardwareMap); // no Globals.USE_VISION flip: it would stick for later OpModes
        robot.balls.start();
        robot.drivetrain.setPoseEstimate(new Pose2d(TEST_X, TEST_Y, 0)); // as if on red's half, below the hive, facing +x

        String lastChase = "none yet";
        while (opModeInInit() || opModeIsActive()) {
            if (opModeIsActive() && gamepad1.a) {
                ClusterChaser chaser = new ClusterChaser(robot);
                chaser.start(CHASE_CLUSTERS, BUDGET_MS);
                while (opModeIsActive() && !gamepad1.b) {
                    robot.update();
                    if (!chaser.update()) break;
                }
                chaser.finish(); // stops the drive and the intake
                lastChase = "swept " + chaser.collected + " cluster(s)" + (gamepad1.b ? " (aborted)" : "");
            }
            if (opModeIsActive()) robot.drivetrain.drive(gamepad1);
            robot.update();

            telemetry.addData("Limelight connected", robot.balls.getLimelight().isConnected());
            telemetry.addData("Tracked balls", robot.balls.getTrackedBalls().size());
            BallClusterer.Target t = robot.balls.getTarget();
            telemetry.addData("Best cluster", t == null ? "none" : String.format("%d balls, %.0f in away",
                    t.cluster.balls.size(), t.cluster.centroid.minus(Globals.ROBOT_POSITION.toVec2()).mag()));
            telemetry.addData("Last chase", lastChase);
            telemetry.addLine("A = chase + intake, B = abort");
            telemetry.update();
        }
        robot.balls.stop();
    }
}
