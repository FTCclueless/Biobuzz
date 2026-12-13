package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

@Config
@Autonomous(name = "2tip", group = "Auto")
public class TwoTip extends PedroAutoBase {
    public static double FULL_INTAKE_AT = 0.8;
    public static long FIRST_SHOT_MS = 2500;
    public static long SHOT_MS = 2000;
    public static double GARDEN_EXTRA_IN = 1;
    public static long GARDEN_WAIT_MS = 1000;
    public static double FLOWER_LIFT = 0.1;
    public static long FLOWER_LIFT_WAIT_MS = 750;
    public static long FLOWER_LOWER_MS = 300;
    public static long NUDGE_TIMEOUT_MS = 1000;

    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected String title() {
        return "2tip";
    }

    @Override
    protected Pose startPose() {
        return p(55.625, 11.5625, 270);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose garden = p(7.625, 11.625, 270);
        Pose shot1 = p(35.21441303741066, 23.040101693490698, 270);
        Pose topFlower = p(46.75, 118.75, 90);
        Pose topFlowerIn = p(46.75, 126.875, 90);
        Pose gardenIn = p(7.625, 11.625 - GARDEN_EXTRA_IN, 270);
        Pose leftStage = p(23.338064236111112, 47.092033920940175, 180);
        Pose leftFlower = p(13.660062793911909, 47.06583707342645, 180);
        Pose park = p(10.75, 94.75, 90);

        robot.intake.manualPivots = true;
        shoot(FIRST_SHOT_MS);

        go(curve(start, p(4.75, 28.75, 0), garden).constant(facing(270)));
        nudge(garden, gardenIn);
        pause(GARDEN_WAIT_MS);

        go(line(gardenIn, shot1).constant(facing(270)));
        shoot(SHOT_MS);

        go(curve(shot1, p(22.819918536324785, 31.139483173076936, 0), p(22.587434823820463, 110.71823682726537, 0), topFlower)
                .heading(Interpolator.piecewise()
                        .until(0.05, Interpolator.constant(facing(270)))
                        .until(0.2, Interpolator.linear(facing(270), facing(70)))
                        .until(1, Interpolator.linear(facing(70), facing(90)))));
        shoot(SHOT_MS);

        flower(true);
        pushInto(topFlower, topFlowerIn, 0);
        robot.intake.setFlowerLift(FLOWER_LIFT);
        pause(FLOWER_LIFT_WAIT_MS);
        robot.intake.setFlowerLift(0);
        pause(FLOWER_LOWER_MS);
        follow(line(topFlowerIn, topFlower).constant(facing(90)));
        flower(false);
        shoot(SHOT_MS);

        go(curve(topFlower, p(19.963174412393165, 102.9550547542735, 0), p(40.30136332752901, 44.496038598812184, 0), leftStage)
                .heading(Interpolator.piecewise()
                        .until(0.85, Interpolator.tangent)
                        .until(1, Interpolator.linear(facing(240.18), facing(180)))));

        flower(true);
        pushInto(leftStage, leftFlower, FLOWER_PICK_MS);
        flower(false);

        go(curve(leftFlower, p(39.83890534443451, 49.303764413738485, 0), park)
                .heading(Interpolator.piecewise()
                        .until(0.3, Interpolator.constant(facing(180)))
                        .until(1, Interpolator.linear(facing(180), facing(90)))));
    }

    private void nudge(Pose from, Pose to) {
        robot.drivetrain.follow(line(from, to).constant(to.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(PUSH_SPEED)));
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, NUDGE_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop();
    }

    private void shoot(long ms) {
        if (PATHS_ONLY || !opModeIsActive()) return;
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        long end = System.currentTimeMillis() + ms;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            robot.shooter.manualShoot();
            robot.update();
        }
        robot.shooter.setShooterBlocker(true);
        robot.update();
    }

    private void go(Path path) {
        if (PATHS_ONLY) {
            follow(path);
            return;
        }
        slowIntake();
        follow(path, FULL_INTAKE_AT, this::fullIntake);
    }

    private void slowIntake() {
        robot.intake.transferOnIntake = false;
        robot.intake.slowIntake = true;
        robot.intake.intake();
    }

    private void fullIntake() {
        robot.intake.transferOnIntake = true;
        robot.intake.slowIntake = false;
        robot.intake.intake();
    }
}
