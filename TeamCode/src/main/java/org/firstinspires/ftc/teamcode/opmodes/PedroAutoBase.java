package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.PedroCoords;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.Utils;
import org.firstinspires.ftc.teamcode.vision.BallDetection;
import org.firstinspires.ftc.teamcode.vision.ClusterChaser;

import java.util.Locale;

@Config
public abstract class PedroAutoBase extends LinearOpMode {
    public static boolean PATHS_ONLY = false;
    public static boolean TURRET_IN_AUTO = true;
    public static long TURN_TIMEOUT_MS = 1500;
    public static long FLOWER_MOVE_MS = 2000;
    public static long FOLLOW_TIMEOUT_MS = 6000;
    public static long READY_TIMEOUT_MS = 1500;
    public static long SHOOT_MS = 1000;
    public static long HIVE_HOLD_LIMIT_MS = 1500;
    public static long FLOWER_PICK_MS = 1500;
    public static double CHASE_LATEST_S = 16;
    public static long SPILL_CHASE_MS = 3000;
    public static int SPILL_MAX_CLUSTERS = 2;
    /** Garden: how long to sit at the end of the straight push into the balls. */
    public static long GARDEN_PICK_MS = 1000;
    /** Max path speed (fraction) for the straight push into the garden / a flower. */
    public static double PUSH_SPEED = 0.35;
    /** How square the robot must be at the staging point before pushing in, and how long to try. */
    public static double SQUARE_TOL_IN = 1.0, SQUARE_TOL_DEG = 2.0;
    public static long SQUARE_TIMEOUT_MS = 1000;
    /** Stand still this long before every volley, so each shot starts from rest. */
    public static long SETTLE_MS = 300;

    protected Robot robot;
    private boolean red;
    private long startedAt;

    protected abstract boolean red();

    protected abstract String title();

    protected abstract Pose startPose();

    protected abstract void route();

    protected boolean vision() {
        return false;
    }

    protected boolean preAimTurret() {
        return false;
    }

    /** Shot blocker open (up) during init; it closes as usual once the auto starts. */
    protected boolean blockerOpenInInit() {
        return false;
    }

    /** Both intakes held down from init on, idle included. */
    protected boolean intakesDown() {
        return false;
    }

    protected Pose p(double pedroX, double pedroY, double pedroHeadingDeg) {
        Pose field = PedroCoords.toField(pedroX, pedroY, pedroHeadingDeg);
        return red ? field : PedroCoords.mirror(field);
    }

    protected Pose facing(double pedroHeadingDeg) {
        return p(72, 72, pedroHeadingDeg);
    }

    protected double elapsedS() {
        return (System.currentTimeMillis() - startedAt) / 1000.0;
    }

    @Override
    public void runOpMode() {
        red = red();
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(red ? BiobuzzField.Side.RED : BiobuzzField.Side.BLUE);

        robot = new Robot(hardwareMap, true);
        robot.setStopChecker(this::isStopRequested);
        robot.shooter.turretKilled = !TURRET_IN_AUTO;
        robot.shooter.blockerOpenWhileIdle = blockerOpenInInit();
        robot.shooter.setShooterBlocker(!blockerOpenInInit());
        if (vision() && robot.balls == null) {
            try {
                robot.balls = new BallDetection(hardwareMap);
                robot.balls.start();
            } catch (Exception e) {
                robot.balls = null;
            }
        }

        Pose s = startPose();
        Pose2d startPose = new Pose2d(s.x(), s.y(), s.heading());
        robot.drivetrain.setPoseEstimate(startPose);
        Globals.AUTO_ENDING_POSE = startPose.clone();
        robot.shooter.turretTrackWhileIdle = preAimTurret() && !PATHS_ONLY && TURRET_IN_AUTO;
        robot.intake.manualPivots = intakesDown();

        while (opModeInInit()) {
            robot.update();
            telemetry.addLine(title());
            telemetry.addData("Place", String.format(Locale.US, "centre (%.1f, %.1f), facing %.0f deg",
                    s.x(), s.y(), Math.toDegrees(s.heading())));
            telemetry.addData("Paths only", PATHS_ONLY);
            if (vision()) telemetry.addData("Limelight", robot.balls == null ? "not found: normal route" : "ready");
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: nearest cell" : robot.hive.describe());
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;
        startedAt = System.currentTimeMillis();
        robot.shooter.blockerOpenWhileIdle = false;

        if (!PATHS_ONLY) {
            robot.shooter.setManual(false);
            robot.shooter.reqAim(true);
            robot.intake.intake();
        }

        route();

        robot.shooter.turretTrackWhileIdle = false;
        robot.shooter.reqStop(true);
        robot.intake.stop();
        if (robot.balls != null) robot.balls.stop();
        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }

    protected void follow(Path path) {
        follow(path, null);
    }

    protected void follow(Path path, Runnable halfway) {
        follow(path, 0.5, halfway);
    }

    protected void follow(Path path, double at, Runnable action) {
        robot.drivetrain.follow(path);
        long giveUpAt = System.currentTimeMillis() + FOLLOW_TIMEOUT_MS;
        boolean actionDone = action == null;
        while (opModeIsActive() && robot.drivetrain.isBusy() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            if (!actionDone && robot.drivetrain.follower.parametricCompletion() >= at) {
                action.run();
                actionDone = true;
            }
        }
        if (!actionDone) action.run();
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop();
    }

    protected void driveTo(Pose target) {
        Pose2d here = Globals.ROBOT_POSITION;
        double h = here.heading + Utils.headingClip(target.heading() - here.heading);
        follow(line(new Pose(here.x, here.y, here.heading), new Pose(target.x(), target.y(), h)).linear(here.heading, h));
    }

    /**
     * Intake approach, the same every time: stop at stage and turn square to spot's heading, drive
     * straight in to spot at that heading (slowly), then wait dwellMs. Stage must be behind spot on
     * the line along spot's heading.
     */
    protected void pushInto(Pose stage, Pose spot, long dwellMs) {
        Pose2d square = new Pose2d(stage.x(), stage.y(), spot.heading());
        robot.drivetrain.goToPoint(square);
        robot.waitWhileWithTimeout(() -> !near(square), SQUARE_TIMEOUT_MS);
        follow(line(new Pose(stage.x(), stage.y(), spot.heading()), spot).constant(spot.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(PUSH_SPEED)));
        pause(dwellMs);
    }

    private static boolean near(Pose2d t) {
        Pose2d h = Globals.ROBOT_POSITION;
        return Math.hypot(h.x - t.x, h.y - t.y) <= SQUARE_TOL_IN
                && Math.abs(Utils.headingClip(h.heading - t.heading)) <= Math.toRadians(SQUARE_TOL_DEG);
    }

    protected boolean chaseSpill(Pose look) {
        if (PATHS_ONLY || !opModeIsActive() || robot.balls == null || elapsedS() > CHASE_LATEST_S) return false;
        if (robot.hive != null) {
            robot.waitWhileWithTimeout(robot.hive::tipping, HIVE_HOLD_LIMIT_MS);
            if (robot.hive.tipCount() == 0 && robot.hive.seenWithin(1000)) return false;
        }
        robot.intake.intake();
        // The tracker runs all auto: if balls were already seen on the way, go straight for them.
        if (robot.balls.getTarget() == null) driveTo(look);
        new ClusterChaser(robot).run(SPILL_MAX_CLUSTERS, SPILL_CHASE_MS);
        robot.intake.intake();
        return true;
    }

    protected void pause(long ms) {
        robot.waitFor(ms);
    }

    protected void turnTo(Pose heading) {
        turnToRadians(heading.heading());
    }

    private void turnToRadians(double heading) {
        Pose2d here = Globals.ROBOT_POSITION;
        Pose2d target = new Pose2d(here.x, here.y, heading);
        robot.drivetrain.goToPoint(target);
        robot.waitWhileWithTimeout(() -> !near(target), TURN_TIMEOUT_MS);
    }

    private void faceHive() {
        robot.shooter.updateBallTarget();
        Pose2d here = Globals.ROBOT_POSITION;
        turnToRadians(Math.atan2(robot.shooter.ballTarget.getY() - here.y, robot.shooter.ballTarget.getX() - here.x));
    }

    protected void volley() {
        if (PATHS_ONLY || !opModeIsActive()) return;
        pause(SETTLE_MS); // the shooter keeps aiming meanwhile, so this mostly overlaps the READY wait
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        long left = SHOOT_MS;
        long last = System.currentTimeMillis();
        long giveUpAt = last + Shooter.TRANSFER_STOP_MS + SHOOT_MS + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            long now = System.currentTimeMillis();
            // Count only feeding time: not the blocker opening, not a hive flip
            if (robot.shooter.state == Shooter.State.SHOOT && !robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }
        robot.shooter.reqStop(true);
        robot.update();
        robot.shooter.reqAim(true);
        robot.intake.intake();
    }

    protected void flower(boolean down) {
        if (PATHS_ONLY) return;
        if (down) robot.intake.enterFlower(); else robot.intake.leaveFlower();
        robot.waitWhileWithTimeout(robot.intake::flowerBusy, FLOWER_MOVE_MS);
    }

    protected void intakeOff() {
        if (PATHS_ONLY) return;
        robot.intake.stop();
    }
}
