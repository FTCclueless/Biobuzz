package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.PedroCoords;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;

import java.util.Locale;

@Config
public abstract class PedroAutoBase extends LinearOpMode {
    public static boolean PATHS_ONLY = false;
    public static long FOLLOW_TIMEOUT_MS = 6000;
    public static long READY_TIMEOUT_MS = 1500;
    public static long SHOOT_MS = 1000;
    public static long HIVE_HOLD_LIMIT_MS = 1500;
    public static long FLOWER_PICK_MS = 2500;

    protected Robot robot;
    private boolean red;

    protected abstract boolean red();

    protected abstract String title();

    protected abstract Pose startPose();

    protected abstract void route();

    protected Pose p(double pedroX, double pedroY, double pedroHeadingDeg) {
        Pose field = PedroCoords.toField(pedroX, pedroY, pedroHeadingDeg);
        return red ? field : PedroCoords.mirror(field);
    }

    @Override
    public void runOpMode() {
        red = red();
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(red ? BiobuzzField.Side.RED : BiobuzzField.Side.BLUE);

        robot = new Robot(hardwareMap, true);
        robot.setStopChecker(this::isStopRequested);
        robot.shooter.setShooterBlocker(true);

        Pose s = startPose();
        Pose2d startPose = new Pose2d(s.x(), s.y(), s.heading());
        robot.drivetrain.setPoseEstimate(startPose);
        Globals.AUTO_ENDING_POSE = startPose.clone();

        while (opModeInInit()) {
            robot.update();
            telemetry.addLine(title());
            telemetry.addData("Place", String.format(Locale.US, "centre (%.1f, %.1f), facing %.0f deg",
                    s.x(), s.y(), Math.toDegrees(s.heading())));
            telemetry.addData("Paths only", PATHS_ONLY);
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: nearest cell" : robot.hive.describe());
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        if (!PATHS_ONLY) {
            robot.shooter.setManual(false);
            robot.shooter.reqAim(true);
            robot.intake.intake();
        }

        route();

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
        robot.drivetrain.follow(path);
        long giveUpAt = System.currentTimeMillis() + FOLLOW_TIMEOUT_MS;
        boolean halfwayDone = halfway == null;
        while (opModeIsActive() && robot.drivetrain.isBusy() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            if (!halfwayDone && robot.drivetrain.follower.parametricCompletion() >= 0.5) {
                halfway.run();
                halfwayDone = true;
            }
        }
        if (!halfwayDone) halfway.run();
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop();
    }

    protected void pause(long ms) {
        robot.waitFor(ms);
    }

    protected void volley() {
        if (PATHS_ONLY || !opModeIsActive()) return;
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        long left = SHOOT_MS;
        long last = System.currentTimeMillis();
        long giveUpAt = last + SHOOT_MS + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            long now = System.currentTimeMillis();
            if (!robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }
        robot.shooter.reqStop(true);
        robot.shooter.reqAim(true);
        robot.intake.intake();
    }

    protected void flower(boolean down) {
        if (PATHS_ONLY) return;
        robot.intake.intake();
        if (robot.intake.isFlowerDown() != down) robot.intake.toggleFlower();
    }

    protected void intakeOff() {
        if (PATHS_ONLY) return;
        robot.intake.stop();
    }
}
