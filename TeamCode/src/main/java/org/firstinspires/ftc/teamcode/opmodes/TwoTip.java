package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;

@Config
@Autonomous(name = "2tip", group = "Auto")
public class TwoTip extends PedroAutoBase {
    public static double FULL_INTAKE_AT = 0.8;
    public static long FIRST_SHOT_MS = 2500;
    public static long SHOT_MS = 2000;
    public static long SHOT_READY_TIMEOUT_MS = 2500;
    public static double GARDEN_EXTRA_IN = 1;
    public static long GARDEN_WAIT_MS = 400;
    public static long GARDEN_SHOT_WAIT_MS = 200; // shot after the garden: transfer waits this long after arriving
    public static double FLOWER_LIFT = 0.05;
    /** First shot from the top flower: the hive's other cell, so the turret swings most of a turn. The gate opens
     *  at once but the transfer waits this long (it's slower than its model says). */
    public static long TURRET_SWING_MS = 1000;
    public static long FLOWER_LIFT_WAIT_MS = 400;
    public static long FLOWER_LOWER_MS = 200;
    public static long NUDGE_TIMEOUT_MS = 1000;
    /** Drive to a shot: the transfer stops at the start, the gate opens this far along (once the transfer's at 0). */
    public static double GATE_OPEN_AT = 0.4;
    /** Park timer: a section starts only if it and the drive to park both fit before AUTO_S. Section lengths are
     *  guesses: tune them from the "starts at" times this auto logs. */
    public static double AUTO_S = 30, PARK_S = 3;
    public static double GARDEN_S = 7, LEFT_FLOWER_S = 6, TOP_SHOT_S = 6, TOP_FLOWER_S = 8;

    @Override
    protected boolean red() {
        return true;
    }

    @Override
    protected String title() {
        return "2tip";
    }

    @Override
    protected boolean preAimTurret() {
        return true;
    }

    @Override
    protected boolean blockerOpenInInit() {
        return true;
    }

    @Override
    protected boolean intakesDown() {
        return true;
    }

    /** The shot after the garden aims at the hive's other cell instead of the nearest one (TwoTipFarGardenShot). */
    protected boolean gardenShotAtFarCell() {
        return false;
    }

    @Override
    protected Pose startPose() {
        return p(72 - 16.62, 72 - 60.03, 270); // measured on the field: x 60.03, y -16.62 (Pedro x = y + 72, y = 72 - x)
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose garden = p(7.625, 11.625, 270);
        Pose shot1 = p(35.21441303741066, 23.040101693490698, 270);
        Pose topFlower = p(46.75, 118.75, 90);
        Pose topFlowerIn = p(46.75, 127.0, 90);
        Pose gardenIn = p(7.625, 11.625 - GARDEN_EXTRA_IN, 270);
        // Each flower: where the robot lines up, then <name>In where it pushes to. The left one pushes along Pedro x,
        // the top one along Pedro y.
        Pose leftFlower = p(23.338064236111112, 47.092033920940175, 180);
        Pose leftFlowerIn = p(15.5, 47.06583707342645, 180);
        Pose park = p(10.75, 94.75, 90);

        // Not picking up from the garden or a flower = intake only, transfer off (teleop's second LB stage).
        if (!PATHS_ONLY) slowIntake();
        shoot(FIRST_SHOT_MS, 0, true); // preloads: the flywheel spins up from 0, so the transfer waits for speed

        if (parkIfLate("garden", GARDEN_S, park)) return;
        go(curve(start, p(4.75, 28.75, 0), garden).constant(facing(270)));
        nudge(garden, gardenIn);
        pause(GARDEN_WAIT_MS);

        // The far cell isn't the nearest one at shot1, so the override holds through the shot, not just the drive.
        if (gardenShotAtFarCell() && !PATHS_ONLY)
            robot.shooter.targetOverride = BiobuzzField.hiveCell(red(), shot1.x() >= 0 ? -1 : 1);
        travelToShot(line(gardenIn, shot1).constant(facing(270))); // done intaking: transfer off, then the gate
        shoot(SHOT_MS, GARDEN_SHOT_WAIT_MS);
        robot.shooter.targetOverride = null;

        if (parkIfLate("left flower", LEFT_FLOWER_S, park)) return;
        go(line(shot1, leftFlower).linear(shot1.heading(), leftFlower.heading()));
        pickFlower(leftFlower, leftFlowerIn, false);

        if (parkIfLate("top shot", TOP_SHOT_S, park)) return;
        preAim(topFlower); // the other hive cell: start the turret's swing now, not when the robot crosses the middle
        travel(curve(leftFlower, p(40.30136332752901, 44.496038598812184, 0),
                p(19.963174412393165, 102.9550547542735, 0), topFlower)
                .linear(leftFlower.heading(), topFlower.heading()));
        robot.shooter.targetOverride = null;
        shoot(SHOT_MS, TURRET_SWING_MS);

        if (parkIfLate("top flower", TOP_FLOWER_S, park)) return;
        pickFlower(topFlower, topFlowerIn, true);
        shoot(SHOT_MS, 0);

        travel(line(topFlower, park).constant(facing(90)));
    }

    /** Before a section: if it and the drive to park won't both fit, park from wherever the robot is. Checked only
     *  between sections, so each one ends with the flower up and the shot done. */
    private boolean parkIfLate(String section, double sectionS, Pose park) {
        telemetry.log().add("2tip %s starts at %.1f s", section, elapsedS());
        if (elapsedS() + sectionS + PARK_S <= AUTO_S) return false;
        telemetry.log().add("2tip out of time: parking instead of %s", section);
        if (!PATHS_ONLY) {
            robot.shooter.armShot(false);
            robot.shooter.targetOverride = null;
            slowIntake();
        }
        driveTo(park);
        return true;
    }

    private void nudge(Pose from, Pose to) {
        robot.drivetrain.follow(line(from, to).constant(to.heading())
                .with(Constants.foresightConfig.maxPathSpeed.at(PUSH_SPEED)));
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, NUDGE_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop();
    }

    /**
     * Both flowers, the same way: flower down (back intake up first), drive in, lift it a little and wait, lower
     * it, back out to the stage (roller only, transfer off), then retract all the way. armForShot: a shot follows
     * here, so the gate opens during the back-out.
     */
    private void pickFlower(Pose stage, Pose spot, boolean armForShot) {
        if (!PATHS_ONLY) fullIntake(); // intaking: roller and transfer
        flower(true);
        pushInto(stage, spot, 0);
        if (!PATHS_ONLY) robot.intake.setFlowerLift(FLOWER_LIFT);
        pause(FLOWER_LIFT_WAIT_MS);
        if (!PATHS_ONLY) robot.intake.setFlowerLift(0);
        pause(FLOWER_LOWER_MS);
        // Done intaking: roller only from here (the flower keeps it on and stays down), so the transfer's surely off by the shot.
        if (!PATHS_ONLY) robot.intake.transferOnIntake = false;
        follow(line(spot, stage).constant(spot.heading()));
        if (armForShot) armShot(); // after the back-out: the transfer's had that long to stop before the gate opens
        flower(false);
        if (!PATHS_ONLY) slowIntake();
    }

    /** For the drive to spot: aim at the hive cell on spot's side (what nearest-cell picks once there), so the
     *  turret swings during the drive. Clear targetOverride on arrival. */
    private void preAim(Pose spot) {
        if (!PATHS_ONLY) robot.shooter.targetOverride = BiobuzzField.hiveCell(red(), spot.x() >= 0 ? 1 : -1); // p() poses are already field coordinates
    }

    private void armShot() {
        if (!PATHS_ONLY) robot.shooter.armShot(true);
    }

    private void shoot(long ms, long waitMs) {
        shoot(ms, waitMs, false);
    }

    /** Shoot for ms once READY; for the first waitMs the gate is open but the transfer stays at 0. atSpeed: the
     *  transfer also waits for the flywheel to be at speed (up to SHOT_READY_TIMEOUT_MS), and ms counts from then. */
    private void shoot(long ms, long waitMs, boolean atSpeed) {
        if (PATHS_ONLY || !opModeIsActive()) return;
        Shooter shooter = robot.shooter;
        robot.waitWhileWithTimeout(() -> shooter.state != Shooter.State.READY, SHOT_READY_TIMEOUT_MS);
        if (!opModeIsActive()) return;
        if (shooter.state != Shooter.State.READY) {
            shooter.armShot(false);
            telemetry.log().add("2tip skipped: %s, flywheel %.0f / %.0f",
                    shooter.state,
                    shooter.flywheel.getFilteredVelocity(), shooter.flywheel.getTargetVelocity());
            telemetry.update();
            return;
        }
        long feedAt = System.currentTimeMillis() + waitMs;
        long giveUpAt = feedAt + SHOT_READY_TIMEOUT_MS; // never at speed: feed anyway rather than keep the balls
        long end = Long.MAX_VALUE; // set when the transfer starts
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            long now = System.currentTimeMillis();
            if (end == Long.MAX_VALUE && now >= feedAt && (!atSpeed || shooter.atVel() || now >= giveUpAt)) end = now + ms;
            shooter.manualShoot(end != Long.MAX_VALUE);
            robot.update();
        }
        shooter.armShot(false);
        shooter.setShooterBlocker(true);
        slowIntake();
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

    /** Any drive that isn't into the garden or a flower, as teleop does: intake only, transfer stopped. A transfer
     *  still running at a shot presses a ball into the gate, and it fires the moment the gate opens. */
    private void travel(Path path) {
        if (!PATHS_ONLY) slowIntake();
        follow(path);
    }

    /** travel() that ends in a shot: the transfer stops first, the gate opens GATE_OPEN_AT of the way, so the shot
     *  feeds on arrival but the gate never opens on a running transfer. */
    private void travelToShot(Path path) {
        if (PATHS_ONLY) {
            follow(path);
            return;
        }
        slowIntake();
        follow(path, GATE_OPEN_AT, this::armShot);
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
