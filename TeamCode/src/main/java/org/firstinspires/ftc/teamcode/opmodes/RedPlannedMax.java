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
import org.firstinspires.ftc.teamcode.vision.ClusterChaser;

/**
 * Red planned auto, Max: Every pickup the planner could fit: flowers, garden and spill, best order, park.
 *
 * Routes come from AutoPlanner (test side): it searched start spots, shot spots, pickup order and
 * headings for the most points that fit in 28.5 s, keeping the whole robot clear of the HIVE frame.
 * Rerun it and regenerate (gen_autos.py) instead of hand-editing poses; AutoRouteTest checks they match.
 *  - FULL FIELD: 88 pts, 24.6 s modelled. Place: centre (2.0, -63.0), facing -90 deg.
 *  - PARTNER-SAFE: 88 pts, 26.0 s modelled, picks and shots on the audience (+x) half
 *    of our side only, the other half left to the partner. Place: centre (10.0, -63.0), facing 90 deg.
 * Choose in INIT: gamepad1 dpad left = full field, dpad right = partner-safe.
 *
 * Each volley aims at the cell the AprilTags say is up; with no tags seen yet, at the cell the plan
 * expects up (each volley tips the hive). A volley that ends past its "latest" time means the rest
 * won't fit: the robot parks instead.
 */
@Config
@Autonomous(name = "Red Planned: Max", group = "Planned")
public class RedPlannedMax extends LinearOpMode {
    public static boolean PARTNER_SAFE = false;
    /** Wait after START, e.g. to let a partner clear out. Counts against the time guard. */
    public static long START_DELAY_MS = 0;
    /** A path that hasn't finished by now is abandoned: a robot pinned on a wall never finishes. */
    public static long FOLLOW_TIMEOUT_MS = 4000;
    /** Give the flywheel this long to read READY, then fire at whatever speed it reached. */
    public static long READY_TIMEOUT_MS = 1500;
    /** Feed time with the hive settled; HIVE_HOLD_LIMIT_MS caps the extra wait for flips. */
    public static long SHOOT_MS = 1000, HIVE_HOLD_LIMIT_MS = 1500;
    /** Dwell at a flower with the flower intake down (planner assumed 2.5 s). */
    public static long FLOWER_PICK_MS = 2500;
    /** Cluster chase per spill (planner assumed 4.0 s + 0.5 s to see it). */
    public static long SPILL_CHASE_MS = 4000;
    public static int SPILL_MAX_CLUSTERS = 2;

    static final boolean RED = true;
    static final Pose FULL_START = p(2.0, -63.0, -90);
    static final Pose SAFE_START = p(10.0, -63.0, 90);
    static final Pose FULL_PARK = p(-36.0, -60.0, 0);
    static final Pose SAFE_PARK = p(-36.0, -60.0, 0);

    static Pose p(double x, double y, double headingDeg) { return new Pose(x, y, Math.toRadians(headingDeg)); }

    private Robot robot;
    private long startedAt;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.AUTO;
        BiobuzzField.setSide(BiobuzzField.Side.RED);

        robot = new Robot(hardwareMap, true); // vision: hive tracker (AprilTags) + ball clusters (Limelight)
        robot.setStopChecker(this::isStopRequested);
        robot.shooter.setShooterBlocker(true);
        boolean safe = PARTNER_SAFE;
        place(safe);

        while (opModeInInit()) {
            if (gamepad1.dpad_left && safe) place(safe = false);
            if (gamepad1.dpad_right && !safe) place(safe = true);
            robot.update();
            telemetry.addLine("Red Planned: Max   (dpad left = full field, right = partner-safe)");
            telemetry.addData("Route", safe ? "PARTNER-SAFE, 88 pts" : "FULL FIELD, 88 pts");
            telemetry.addData("Place", safe ? "centre (10.0, -63.0), facing 90 deg" : "centre (2.0, -63.0), facing -90 deg");
            telemetry.addData("Hive up cell", robot.hive == null ? "no AprilTag camera: planned cell" : robot.hive.describe());
            if (robot.balls == null) telemetry.addLine("No Limelight: spill loads will be skipped");
            telemetry.addData("Pose reset", robot.drivetrain.getPoseResetStatus());
            telemetry.update();
        }
        if (isStopRequested()) return;

        startedAt = System.currentTimeMillis();
        robot.waitFor(START_DELAY_MS);
        robot.shooter.setManual(false);
        robot.shooter.reqAim(true); // spins up and tracks while driving
        if (safe) runPartnerSafe(); else runFullField();

        robot.shooter.reqStop(true);
        robot.shooter.targetOverride = null;
        if (robot.balls != null) robot.balls.stop();
        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        telemetry.addData("done in (s)", "%.1f", elapsedS());
        telemetry.addData("ended at", Globals.ROBOT_POSITION.toString());
        telemetry.update();
    }

    private void runFullField() {
        driveTo(p(3.0, -57.0, -60));
        if (!volley(1, 6.12)) { park(FULL_PARK); return; }  // volley 1: +x (audience) cell
        flower(p(13.5, -63.5, 0));  // wall flower
        driveTo(p(15.0, -51.0, -45));
        if (!volley(-1, 12.31)) { park(FULL_PARK); return; }  // volley 2: -x (far) cell
        garden(p(63.0, -46.0, -90), p(63.0, -62.5, -90));
        driveTo(p(-18.0, -48.0, 75));
        if (!volley(1, 19.25)) { park(FULL_PARK); return; }  // volley 3: +x (audience) cell
        flower(p(-63.5, -34.5, 90));  // rear-wall flower
        driveTo(p(-18.0, -48.0, -75));
        if (!volley(-1, 27.04)) { park(FULL_PARK); return; }  // volley 4: -x (far) cell
        park(FULL_PARK);
    }

    private void runPartnerSafe() {
        driveTo(p(15.0, -51.0, -45));
        if (!volley(1, 5.01)) { park(SAFE_PARK); return; }  // volley 1: +x (audience) cell
        flower(p(13.5, -63.5, 0));  // wall flower
        driveTo(p(15.0, -51.0, -45));
        if (!volley(-1, 11.21)) { park(SAFE_PARK); return; }  // volley 2: -x (far) cell
        garden(p(63.0, -46.0, -90), p(63.0, -62.5, -90));
        driveTo(p(18.0, -48.0, -30));
        if (!volley(1, 17.61)) { park(SAFE_PARK); return; }  // volley 3: +x (audience) cell
        if (spill(p(40.0, -44.0, 130))) {  // nothing spilled / no Limelight: skip this load
            driveTo(p(18.0, -48.0, -30));
            if (!volley(-1, 26.37)) { park(SAFE_PARK); return; }  // volley 4: -x (far) cell
        }
        park(SAFE_PARK);
    }

    private void place(boolean safe) {
        Pose s = safe ? SAFE_START : FULL_START;
        Pose2d start = new Pose2d(s.x(), s.y(), s.heading());
        robot.drivetrain.setPoseEstimate(start);
        Globals.AUTO_ENDING_POSE = start.clone(); // teleop starts from a real pose even if this is stopped early
    }

    private double elapsedS() { return (System.currentTimeMillis() - startedAt) / 1000.0; }

    /** Straight line from wherever we are, turning the short way. */
    private void driveTo(Pose target) {
        Pose2d here = Globals.ROBOT_POSITION;
        double h = here.heading + Utils.headingClip(target.heading() - here.heading);
        follow(line(new Pose(here.x, here.y, here.heading), new Pose(target.x(), target.y(), h)).linear(here.heading, h));
    }

    private void follow(Path path) {
        robot.drivetrain.follow(path);
        robot.waitWhileWithTimeout(robot.drivetrain::isBusy, FOLLOW_TIMEOUT_MS);
        if (robot.drivetrain.isBusy()) robot.drivetrain.stop(); // pinned on something: stop pushing, carry on
    }

    private void park(Pose spot) {
        robot.shooter.reqStop(true);
        driveTo(spot);
    }

    /**
     * Fire everything we carry. side: the cell (+1 = +x) the plan expects up, used only while the camera
     * hasn't seen the hive. Returns false when it ends after latestS: the rest of the plan won't fit.
     */
    private boolean volley(int side, double latestS) {
        robot.shooter.targetOverride = robot.hive == null || robot.hive.upSide() == 0 ? BiobuzzField.hiveCell(RED, side) : null;
        robot.waitWhileWithTimeout(() -> robot.shooter.state != Shooter.State.READY, READY_TIMEOUT_MS);
        // AIMING ignores reqShoot: out of reach of the table speed, fire at the speed it got to.
        if (robot.shooter.state == Shooter.State.AIMING) robot.shooter.state = Shooter.State.READY;
        robot.shooter.reqShoot(true);
        // Only time with the hive settled counts: a flip holds the balls, it doesn't use up the volley.
        long left = SHOOT_MS, last = System.currentTimeMillis(), giveUpAt = last + SHOOT_MS + HIVE_HOLD_LIMIT_MS;
        while (left > 0 && opModeIsActive() && System.currentTimeMillis() < giveUpAt) {
            robot.update();
            long now = System.currentTimeMillis();
            if (!robot.shooter.hiveHold()) left -= now - last;
            last = now;
        }
        robot.shooter.reqStop(true);
        robot.shooter.reqAim(true);
        robot.shooter.targetOverride = null;
        return elapsedS() <= latestS;
    }

    /** Intake on, line up at the garden lane's open end, sweep along the wall to the far end. */
    private void garden(Pose entry, Pose exit) {
        robot.intake.intake();
        driveTo(entry);
        follow(line(entry, exit).constant(exit.heading()));
    }

    /** Nose into the flower's bottom with the flower intake down, wait, lift it. */
    private void flower(Pose at) {
        robot.intake.intake();
        driveTo(at);
        if (!robot.intake.isFlowerDown()) robot.intake.toggleFlower();
        robot.waitFor(FLOWER_PICK_MS);
        if (robot.intake.isFlowerDown()) robot.intake.toggleFlower();
    }

    /** Face where the down cell's balls land and chase clusters. False: nothing to chase, skip the load. */
    private boolean spill(Pose look) {
        if (robot.balls == null || !hiveSpilled()) return false;
        robot.intake.intake();
        driveTo(look);
        new ClusterChaser(robot).run(SPILL_MAX_CLUSTERS, SPILL_CHASE_MS);
        return true;
    }

    /** The hive tipped, or the camera couldn't tell (then assume it did). */
    private boolean hiveSpilled() {
        if (robot.hive == null) return true;
        robot.waitWhileWithTimeout(robot.hive::tipping, HIVE_HOLD_LIMIT_MS); // a flip still settling
        return robot.hive.tipCount() > 0 || !robot.hive.seenWithin(1000);
    }
}
