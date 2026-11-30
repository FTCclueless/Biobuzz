package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.Utils;

/**
 * LEAVE + PARK from the corner beside the LOADING ZONE: the robot starts 6 in short of the zone (G304.E).
 *
 * Placement: right side flat on the blue wall, back on the side wall at the drivers' left, facing -x.
 */
@Config
@Autonomous(name = "Blue Corner Park", group = "Simple")
public class BlueCornerPark extends LinearOpMode {
    /** Wait after START, e.g. to stay out of an alliance partner's way. */
    public static long START_DELAY_MS = 0;
    /** A path that hasn't finished by now is abandoned: a robot pinned on a wall never finishes. */
    public static long FOLLOW_TIMEOUT_MS = 5000;
    /** Drive this much past the park pose, so a robot stopping just short still counts. */
    public static double PARK_EXTRA_IN = 1.0;

    static Pose2d startPose() { return new Pose2d(72 - Globals.ROBOT_LENGTH / 2, 72 - Globals.ROBOT_WIDTH / 2, Math.PI); }

    /** The BLUE park pose, PARK_EXTRA_IN further along the drive. */
    static Pose parkEnd() {
        Pose2d s = startPose();
        Pose to = BiobuzzField.BLUE_PARK;
        double dx = to.x() - s.x, dy = to.y() - s.y, len = Math.hypot(dx, dy);
        if (len < 1e-9) return to;
        return new Pose(to.x() + dx / len * PARK_EXTRA_IN, to.y() + dy / len * PARK_EXTRA_IN, to.heading());
    }

    private Robot robot;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(BiobuzzField.Side.BLUE);

        robot = new Robot(hardwareMap); // no shooting, so no vision
        robot.setStopChecker(this::isStopRequested);
        Pose2d start = startPose();
        robot.drivetrain.setPoseEstimate(start);
        Globals.AUTO_ENDING_POSE = start.clone(); // teleop starts from a real pose even if this is stopped early
        robot.shooter.setShooterBlocker(true);

        Path park = line(Utils.fromPose2d(start), parkEnd()).constant(start.heading);

        while (opModeInInit()) {
            robot.update();
            telemetry.addLine("Blue Corner Park: right side flat on the blue wall, back on the side wall at the drivers' left, facing -x");
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        robot.waitFor(START_DELAY_MS);
        follow(park);

        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }

    private void follow(Path path) {
        robot.drivetrain.follow(path);
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, FOLLOW_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop(); // stop pushing; a finished path keeps holding
    }
}
