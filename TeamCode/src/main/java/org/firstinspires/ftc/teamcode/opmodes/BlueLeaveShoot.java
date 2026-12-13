package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.Utils;

/**
 * LEAVE, then fire the preloads at whichever cell of the blue hive is up (AprilTags; nearest cell if
 * the camera hasn't seen it). A flip mid-volley holds the balls until the hive settles and the turret
 * has swung to the new up cell.
 *
 * Placement: right side flat on the blue wall, centred in front of the hive, facing -x.
 */
@Config
@Autonomous(name = "Blue Leave + Shoot", group = "Simple")
public class BlueLeaveShoot extends LinearOpMode {
    /** How far to drive from the wall toward the centre line before shooting (in). */
    public static double LEAVE_DISTANCE = 12;
    /** Wait after START, e.g. to stay out of an alliance partner's way. */
    public static long START_DELAY_MS = 0;
    /** A path that hasn't finished by now is abandoned: a robot pinned on a wall never finishes. */
    public static long FOLLOW_TIMEOUT_MS = 5000;
    /** Give the flywheel this long to read READY, then fire at whatever speed it reached. */
    public static long READY_TIMEOUT_MS = 3000;
    /** Feed time with the hive settled; HIVE_HOLD_LIMIT_MS caps the extra wait for flips. */
    public static long SHOOT_MS = 1500, HIVE_HOLD_LIMIT_MS = 2000;

    static Pose2d startPose() { return new Pose2d(0, 72 - Globals.ROBOT_WIDTH / 2, Math.PI); }

    static Pose shootSpot() {
        Pose2d s = startPose();
        return new Pose(s.x, s.y - LEAVE_DISTANCE, s.heading);
    }

    private Robot robot;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(BiobuzzField.Side.BLUE);

        robot = new Robot(hardwareMap, true); // vision: the hive tracker reads the up cell from the AprilTags
        robot.setStopChecker(this::isStopRequested);
        Pose2d start = startPose();
        robot.drivetrain.setPoseEstimate(start);
        Globals.AUTO_ENDING_POSE = start.clone(); // teleop starts from a real pose even if this is stopped early
        robot.shooter.setShooterBlocker(true);

        Path leave = line(Utils.fromPose2d(start), shootSpot()).constant(start.heading);

        while (opModeInInit()) {
            robot.update();
            telemetry.addLine("Blue Leave + Shoot: right side on the blue wall, centred, facing -x");
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: nearest cell" : robot.hive.describe());
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        robot.waitFor(START_DELAY_MS);
        robot.shooter.setManual(false);
        robot.shooter.reqAim(true); // spins up and tracks while driving
        follow(leave);
        shoot();

        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }

    private void follow(Path path) {
        robot.drivetrain.follow(path);
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, FOLLOW_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop(); // stop pushing; a finished path keeps holding
    }

    private void shoot() {
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        // AIMING ignores reqShoot: out of reach of the table speed, fire at the speed it got to.
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        // Only feeding time counts: the blocker opening and a hive flip don't use up the volley.
        long left = SHOOT_MS, last = System.currentTimeMillis(),
                giveUpAt = last + Shooter.TRANSFER_STOP_MS + SHOOT_MS + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            long now = System.currentTimeMillis();
            if (robot.shooter.state == Shooter.State.SHOOT && !robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }
        robot.shooter.reqStop(true);
        robot.waitFor(100); // let the stop go through before the OpMode ends
    }
}
