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
import org.firstinspires.ftc.teamcode.utils.LogUtil;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.Utils;

@Config
@Autonomous(name = "One Tip Blue Auto", group = "Auto")
public class OneTipBlueAuto extends LinearOpMode {
    public static double SIZE = 12;
    public static long PAUSE_MS = 600;

    public static long shootDuration = 1000;

    private Robot robot;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(BiobuzzField.Side.BLUE);

        robot = new Robot(hardwareMap, true); // vision: the hive tracker reads the up cell from the AprilTags
        robot.setStopChecker(this::isStopRequested);
        Pose2d startBase = BiobuzzField.field().start();
        robot.drivetrain.setPoseEstimate(startBase);
        Pose startPose = new Pose(startBase.x, startBase.y, startBase.heading);

        robot.shooter.state = Shooter.State.TEST;
        robot.shooter.setShooterBlocker(true);


        Path test = line(new Pose(0, 0).plus(startPose), new Pose(SIZE, 0).plus(startPose)).constant(0);
        Path toFlower = line(startPose, Utils.fromPose2d(BiobuzzField.field().flowerSide())).constant(0);

        Path toGardenNew = line(startPose, Utils.fromPose2d(BiobuzzField.field().garden())).constant(0);
        Path toShootPosAfterTip = line(Utils.fromPose2d(BiobuzzField.field().garden()), BiobuzzField.field().shoot()).constant(0);
        Path toFinalPark = line(BiobuzzField.field().shoot(), BiobuzzField.field().park()).constant(0);

        telemetry.addLine("Blue Auto");
        telemetry.update();
        while (opModeInInit()) {
            robot.update();
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: nearest cell" : robot.hive.describe());
            telemetry.update();
        }
        if (isStopRequested()) return;

        LogUtil.init();
        long startedAt = System.currentTimeMillis();

        long t = System.currentTimeMillis();
        robot.shooter.setManual(false);

        robot.shooter.reqAim(true); // without this the shooter stays in TEST and never reads READY

        //shoot(test, false); // fire preloads
        //robot.intake.intake();
        robot.intake.intake();
        follow(toGardenNew);
        robot.intake.stop();
        robot.intake.feed();
        follow(toShootPosAfterTip);
        shoot(test, false); // already at the shoot spot; `park` is the old y-offset path and leaves the field on red
        follow(toFinalPark);

        //robot.intake.feed();
        //follow(toShoot);
        //shoot(park, false);
        //follow(park);

        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();

        telemetry.addData("done in (s)", "%.1f", (System.currentTimeMillis() - startedAt) / 1000.0);
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }

    private void follow(Path path) {
        robot.drivetrain.follow(path);
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, FOLLOW_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop(); // pinned on something: stop pushing, carry on
    }

    /** A path that hasn't finished by now is abandoned: a robot pinned on a wall never finishes. */
    public static long FOLLOW_TIMEOUT_MS = 5000;
    public static long READY_TIMEOUT_MS = 2500;
    /** Extra wait allowed on top of shootDuration while the hive flips. */
    public static long HIVE_HOLD_LIMIT_MS = 2000;

    private void shoot(Path shootMovement, boolean goToShootPos){
        if (goToShootPos) follow(shootMovement);
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);

        // A target speed out of the flywheel's reach never reads READY, and AIMING ignores reqShoot: fire at the speed it reached.
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        // Only time with the hive settled counts: a flip holds the balls, it doesn't use up the volley.
        long left = shootDuration, last = System.currentTimeMillis(), giveUpAt = last + shootDuration + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            long now = System.currentTimeMillis();
            if (!robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }
        robot.shooter.reqStop(true);
        robot.shooter.reqAim(true);
    }
}
