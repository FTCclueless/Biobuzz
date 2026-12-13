package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_GLOBAL_VELOCITY;
import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_POSITION;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.LogUtil;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.Utils;
import org.firstinspires.ftc.teamcode.utils.Vector3;
import org.firstinspires.ftc.teamcode.utils.priority.PriorityDevice;
import org.firstinspires.ftc.teamcode.utils.priority.nPriorityServo;

@Config
public class Shooter {
    public enum State {
        IDLE,
        AIMING,
        READY,
        SHOOT,
        TEST
    } public State state = State.IDLE;

    private final Robot robot;
    public final Flywheel flywheel;
    public final Turret turret;
    public final nPriorityServo hood, flywheelBlocker;
    private final ShotTable2 shooterTable;
    private final ShotLog shotLog = new ShotLog();

    private boolean aimRequest = false, shootRequest = false, stopRequest = false;
    public boolean turretTrackInManual = false;
    public boolean turretTrackWhileIdle = false;
    /** IDLE leaves the blocker open instead of closing it (an auto's init). */
    public boolean blockerOpenWhileIdle = false;
    /** Turret held at 0 deg in every state (e.g. it's broken or binding); READY then ignores the turret. */
    public boolean turretKilled = false;

    public double targetHoodAngle = 0.0;
    public static double hoodSweep = Math.toRadians(0);
    public static double hoodGearRatio = 1;
    /** Hood servo travel (rad); with hoodSweep and the ratio it sets the launch angles the hood can reach. */
    public static double HOOD_MAX = 1.6;

    private boolean blockerClosed = true;
    private boolean pulseBlockerClosed;
    private long blockerPulseUntilNanos;
    private long blockerOpenedAt = 0; // nanoTime the blocker was last commanded open, 0 = closed
    /** The real blocker is slower than its servo model: the transfer only starts once it has been told to open
     *  this long ago. One value for every shot: teleop's held button, 2tip, and the state machine's READY -> SHOOT. */
    public static long TRANSFER_STOP_MS = 600;
    private long shotPressedAt = 0;
    private boolean manualShot = false, shotBlockerUp = false, holdTransfer = false, shotArmed = false;

    public static double latchBlockPos = 0.24, latchOpenPos = 0.9;

    public Vector3 ballTarget;
    public Vector3 targetOverride = null;
    public double minFlywheelVelocity = 0.0;

    public static double SOTMThreshold = 10;
    /** Shoot-on-the-move: lead the hive by the robot's velocity. Off = always aim at the hive itself. */
    public static boolean SOTM = false;
    public static ShotSolver.Method SOTM_METHOD = ShotSolver.Method.PHYSICS;
    private final ShotSolver shotSolver = new ShotSolver();
    /** SOTM off, or the last SOTM aim is one the hood can make at the wheel's current speed. */
    private boolean sotmReady = true;
    public static double flywheelExitReadyThresh = 50;

    public static boolean autoShootIfInZone = false;

    public static boolean AUTO_STOP_WHEN_EMPTY = true;
    public static long EMPTY_GRACE_MS = 300;
    private long emptySince = -1;
    /** Build the table from the calibrated flight model (ShotCalibration) instead of ShotTable2's rows.
     *  Off until the BallFlight constants come from a fit of this robot's ShotLog session. */
    public static boolean USE_MODEL_TABLE = false;

    /** Flywheel, turret, hood and blocker written every loop they change, even over the loop budget (as the drive
     *  is), so intake and transfer writes are the ones that wait. Off = all ranked together as before. */
    public static boolean CRITICAL_WRITES = true;

    public static boolean forceUpdateVelBool = false;
    public static double forceUpdateVel;

    public Shooter(Robot robot) {
        this.robot = robot;
        forceUpdateVelBool = false; // static: teleop stopped with the override held would leak it into auto

        this.flywheel = new Flywheel(robot);
        this.turret = new Turret(robot);

        this.shooterTable = USE_MODEL_TABLE
                ? ShotCalibration.modelTable(BallFlight.POLLEN, ShotSolver.EXIT_HEIGHT, BiobuzzField.HIVE_CELL_Z,
                        (minLaunchAngle() + maxLaunchAngle()) / 2, ShotSolver.EXIT_RADIUS)
                : new ShotTable2();

        hood = new nPriorityServo(
            new Servo[]{robot.hardwareMap.get(Servo.class, "hood")},
            "hood", nPriorityServo.ServoType.AXON_MINI,
            0, 1, 0.18,
            new boolean[] {false},
            6, 7
        );

        flywheelBlocker = new nPriorityServo(
            new Servo[]{robot.hardwareMap.get(Servo.class, "flywheelBlocker")},
            "flywheelBlocker", nPriorityServo.ServoType.AXON_MINI,
                0, 1, latchBlockPos,
            new boolean[] {true},
            2, 2
        );

        robot.hardwareQueue.addDevices(hood, flywheelBlocker);
        for (PriorityDevice d : new PriorityDevice[]{flywheel.flywheel, turret.servos, hood, flywheelBlocker}) {
            d.setCritical(CRITICAL_WRITES);
        }

        updateBallTarget();
    }

    public void update() {
        updateBlockerPulse();
        switch (state) {
            case IDLE: {
                stopRequest = false;
                // Teleop: pre-spin to the table's slowest shot and keep the turret on the hive, so a shot only waits
                // for the rest. Auto stays at 0 here: IDLE is its init, where the wheel must not spin.
                boolean teleop = Globals.RUNMODE == RunMode.TELEOP;
                flywheel.setTargetVelocity(teleop ? shooterTable.getMinFlywheel() : 0);
                setHoodAngle(0.0);
                setShooterBlocker(!blockerOpenWhileIdle);
                if (teleop || turretTrackWhileIdle) trackHive(); else turret.setTargetAngle(0);

                if (aimRequest) {
                    aimRequest = false;
                    state = State.AIMING;
                }
                break;
            }
            case AIMING: {
                aimRequest = false;

                setShooterBlocker(true);
                //TelemetryUtil.packet.put("Aim: aimLauncherV8", "before");
                //boolean aimResult = aimLauncherV8();
                predictGoal2AxisInterpolate();
                // At a limit the turret "arrives" pointing the wrong way: hold READY until the driver turns the robot.
                boolean turretResult = turretKilled || (turret.inPosition() && !turret.atLimit());
                //TelemetryUtil.packet.put("Aim: aimResult", aimResult);
                //TelemetryUtil.packet.put("Aim: turretResult", turretResult);
                TelemetryUtil.packet.put("Aim: hood.inPosition", hood.inPosition());
                TelemetryUtil.packet.put("Aim: atVel", atVel());
                // An empty or out-of-range shot table gives 0 in/s, which would count as "at speed".
                // SOTM checks the turret, hood and wheel itself, against where they'll be when the ball leaves.
                boolean sotmGate = SOTM && !turretKilled;
                if (sotmGate ? sotmReady : turretResult && this.atVel() && sotmReady /*&& hood.inPosition() && minFlywheelVelocity > 0*/) {
                    state = State.READY;
                }
                flywheel.setTargetVelocity(forceUpdateVelBool ? forceUpdateVel : minFlywheelVelocity);
                setHoodAngle(targetHoodAngle);

                if (stopRequest) {
                    stopRequest = false;
                    aimRequest = false;
                    shootRequest = false;
                    state = State.IDLE;
                }
                break;
            }
            case READY: {
                if ((!SOTM && !this.atVel(flywheelExitReadyThresh) && Globals.RUNMODE == RunMode.TELEOP) || !sotmReady) {
                    state = State.AIMING;
                }

                setShooterBlocker(true);

                predictGoal2AxisInterpolate();

                flywheel.setTargetVelocity(forceUpdateVelBool ? forceUpdateVel : minFlywheelVelocity);
                setHoodAngle(targetHoodAngle);

                if (shootRequest && !hiveHold() /* && (isRobotInZone(0,0,-72,72,-72,-72) || isRobotInZone(48,0,72,24,72,-24)) */) {
                    setShooterBlocker(false);
                    if (blockerPulseUntilNanos == 0 && flywheelBlocker.inPosition() && blockerOpenLongEnough()) {
                        state = State.SHOOT;
                        robot.intake.reqShoot(true);
                    }
                }

                if (autoShootIfInZone && !hiveHold() && isRobotInZone() && Math.hypot(ROBOT_GLOBAL_VELOCITY.x, ROBOT_GLOBAL_VELOCITY.y) < SOTMThreshold) {
                    setShooterBlocker(false);
                    if (blockerPulseUntilNanos == 0 && flywheelBlocker.inPosition() && blockerOpenLongEnough()) {
                        state = State.SHOOT;
                        robot.intake.reqShoot(true);
                    }
                }

                if (stopRequest) {
                    stopRequest = false;
                    shootRequest = false;
                    flywheel.setTargetVelocity(shooterTable.getMinFlywheel());
                    robot.intake.reqShoot(false);
                    robot.intake.reqOff(true);

                    state = State.IDLE;
                }

                break;
            }
            case SHOOT: {
                shootRequest = false;
                predictGoal2AxisInterpolate();
                // Mid-burst, hold the next ball behind the blocker while the shot isn't one to take.
                setShooterBlocker(SOTM && !sotmReady || hiveHold());
                flywheel.setTargetVelocity(forceUpdateVelBool ? forceUpdateVel : minFlywheelVelocity);
                setHoodAngle(targetHoodAngle);

                boolean empty = false;
                /*if (AUTO_STOP_WHEN_EMPTY && robot.intake.getBallCount() == 0) {
                    long now = System.currentTimeMillis();
                    if (emptySince < 0) emptySince = now;
                    empty = now - emptySince >= EMPTY_GRACE_MS;
                } else {
                    emptySince = -1;
                }*/

                if (empty) {
                    emptySince = -1;
                    state = State.IDLE;
                    flywheel.setTargetVelocity(shooterTable.getMinFlywheel());
                    robot.intake.reqOff(true);
                } else if (stopRequest) {
                    stopRequest = false;
                    shootRequest = false;
                    state = State.IDLE;
                    flywheel.setTargetVelocity(shooterTable.getMinFlywheel());
                    robot.intake.reqShoot(false);
                    robot.intake.reqOff(true);
                } else if (autoShootIfInZone && !isRobotInZone()) {
                    state = State.AIMING;
                    robot.intake.reqShoot(false);
                    robot.intake.reqOff(true);
                }
                break;
            }
            case TEST: {
                if (turretTrackInManual) trackHive();
                break;
            }
        }

        if (manualShot || shotArmed) {
            shotSequence();
        } else {
            shotPressedAt = 0;
            shotBlockerUp = false;
        }
        manualShot = false;
        holdTransfer = false;

        updateBlockerPulse();
        // Once per loop, after the states: READY closes then reopens the blocker within one loop, so only
        // what's left at the end of the loop is what the servo actually gets.
        if (blockerClosedNow()) blockerOpenedAt = 0;
        else if (blockerOpenedAt == 0) {
            blockerOpenedAt = System.nanoTime();
            // Every shot path opens the gate here. Not in IDLE: an auto's init opens it, and motors can't run in init.
            if (state != State.IDLE) robot.intake.backOffTransfer();
        }
        flywheel.update();
        logShot(); // every state: ShooterTester's calibration session runs in TEST
        if (turretKilled) turret.setTargetAngle(0); // after the states, so nothing re-aims it this loop
        turret.update();

        updateTelemetry();
    }

    private void updateTelemetry() {
        TelemetryUtil.packet.put("Shooter : state", this.state);
        TelemetryUtil.packet.put("Shooter : Balltarget", ballTarget.toString());
        TelemetryUtil.packet.put("Shooter : goal distance", Math.hypot(ROBOT_POSITION.x - robot.shooter.ballTarget.x, ROBOT_POSITION.y - robot.shooter.ballTarget.y));

        LogUtil.shooterState.set(this.state.toString());
        LogUtil.hoodAngle.set(hood.getTargetAngle());
        Canvas canvas = TelemetryUtil.packet.fieldOverlay();
        canvas.setStroke("#808080");
        canvas.setStrokeWidth(1);
        canvas.strokeLine(ballTarget.x, ballTarget.y, ROBOT_POSITION.x, ROBOT_POSITION.y);
        canvas.setStroke(ballTarget.y < 0 ? "#ff0000" : "#0000ff");
        canvas.setStrokeWidth(2);
        canvas.strokeCircle(ballTarget.x, ballTarget.y, 2.5);
    }

    public void reqShoot (boolean req) { shootRequest = req; }

    public void reqAim (boolean req) { aimRequest = req; }

    public void reqStop (boolean req) { stopRequest = req; }

    public void setManual(boolean on) {
        if (on) {
            state = State.TEST;
            turret.setTargetAngle(0);
            setShooter(Dist.OFF);
        } else {
            state = State.IDLE;
        }
    }

    public void setHoodAngle(double target_angle) { hood.setTargetAngle(target_angle); }



    public void setShooterBlocker(boolean closed) {
        blockerClosed = closed;
        applyBlockerPosition();
    }

    public void pulseShooterBlocker() {
        if (!canPulseBlocker() || blockerPulseUntilNanos != 0) return;
        pulseBlockerClosed = !blockerClosed;
        blockerPulseUntilNanos = System.nanoTime() + 1_000_000_000L;
        applyBlockerPosition();
    }

    private boolean canPulseBlocker() {
        return state == State.AIMING || state == State.READY || state == State.SHOOT
                || (state == State.TEST && Globals.RUNMODE == RunMode.TESTER);
    }

    private void updateBlockerPulse() {
        if (blockerPulseUntilNanos != 0
                && (!canPulseBlocker() || System.nanoTime() - blockerPulseUntilNanos >= 0)) {
            blockerPulseUntilNanos = 0;
            applyBlockerPosition();
        }
    }

    private void applyBlockerPosition() {
        flywheelBlocker.setTargetPos(blockerClosedNow() ? latchBlockPos : latchOpenPos);
    }

    public void manualShoot() { manualShoot(true); }

    /** Held shot. feed = false keeps the transfer at 0 with the gate open (e.g. while the turret swings round);
     *  the gate's TRANSFER_STOP_MS counts meanwhile, so feeding starts as soon as it's allowed. */
    public void manualShoot(boolean feed) {
        manualShot = true;
        holdTransfer = !feed;
    }

    /** Open the gate ahead of a shot (e.g. on the drive to it) and leave the intake alone: the gate's
     *  TRANSFER_STOP_MS counts meanwhile, so the shot feeds as soon as it's taken. Stays until set false. */
    public void armShot(boolean armed) { shotArmed = armed; }

    private void shotSequence() {
        long now = System.currentTimeMillis();
        if (shotPressedAt == 0) shotPressedAt = now;
        setShooterBlocker(false);
        if (!manualShot) return; // only armed: the caller runs the intake (a flower may still be down)
        boolean waited = now - shotPressedAt >= TRANSFER_STOP_MS;
        if (waited && !holdTransfer && flywheelBlocker.inPosition()) shotBlockerUp = true;
        robot.intake.feed(Intake.rollerFeedPower, shotBlockerUp ? Intake.transferFeedPower : 0);
    }

    private boolean blockerOpenLongEnough() {
        return blockerOpenedAt != 0 && System.nanoTime() - blockerOpenedAt >= TRANSFER_STOP_MS * 1_000_000L;
    }

    private boolean blockerClosedNow() { return blockerPulseUntilNanos != 0 ? pulseBlockerClosed : blockerClosed; }

    public void updateBallTarget() {
        int up = robot.hive != null ? robot.hive.upSide() : 0; // AprilTags: which cell is up
        if (up != lastUp && lastUp != 0) retargeting = true; // the other cell: the turret has to swing over
        lastUp = up;
        ballTarget = targetOverride != null ? targetOverride
                : up != 0 ? BiobuzzField.hiveCell(Globals.isRed, up)
                : BiobuzzField.nearestHiveCell(Globals.isRed, ROBOT_POSITION);
    }

    private int lastUp = 0;
    private boolean retargeting = false;

    /** Balls wait behind the blocker while the hive is mid-flip (launching then could move it illegally,
     *  G417) and after it, until the turret has swung to the new up cell. */
    public boolean hiveHold() {
        if (retargeting && turret.inPosition() && !turret.atLimit()) retargeting = false;
        return retargeting || robot.hive != null && robot.hive.tipping();
    }

    /** Point the turret at the nearest hive cell (no shoot-on-the-move lead). */
    private void trackHive() {
        updateBallTarget();
        double bearing = Math.atan2(ballTarget.getY() - ROBOT_POSITION.y, ballTarget.getX() - ROBOT_POSITION.x);
        turret.setAimTargetAngle(Turret.fromFieldBearing(bearing, ROBOT_POSITION.heading));
    }

    public boolean atVel() { return flywheel.atVel(); }
    public boolean atVel(double thresh) { return flywheel.atVel(thresh); }

    // further separation :)
    // bootleg LM1 strat being used in LM2 & LM3 code

    public enum Dist {
        CLOSE(0, 0), // CLOSE / MID / FAR: from ShotTable2, see PRESET_*_IN
        AUTO_POSITION(0.6, 460),
        MID(0, 0),
        FAR(0, 0),
        OFF(0.0, 0.0);

        private final double hoodAngle, flywheelVel;

        Dist(double hoodAngle, double flywheelVel) {
            this.hoodAngle = hoodAngle;
            this.flywheelVel = flywheelVel;
        }
    }

    /** Hood servo angle for a ball launch angle (rad, from horizontal), clipped to the hood's travel. */
    public static double hoodAngleForLaunch(double launchAngle) {
        return Utils.minMaxClip((launchAngle - hoodSweep) * hoodGearRatio, 0, HOOD_MAX);
    }

    public static double minLaunchAngle() { return hoodSweep; }
    /** Where the hood is now (servo model), as a launch angle. */
    public double launchAngleNow() { return hoodSweep + hood.getCurrentAngle() / hoodGearRatio; }
    public static double maxLaunchAngle() { return hoodSweep + HOOD_MAX / hoodGearRatio; }

    /** Fixed shot: flywheel speed (in/s) and launch angle in degrees, same units as ShotTable2. */
    public void setShooter(double flywheelVel, double launchDeg) {
        flywheel.setTargetVelocity(flywheelVel);
        setHoodAngle(targetHoodAngle = hoodAngleForLaunch(Math.toRadians(launchDeg)));
    }

    /** Teleop presets CLOSE / MID / FAR: these ShotTable2 rows (distance, in). Speed and angle come from the table. */
    public static double PRESET_CLOSE_IN = 26, PRESET_MID_IN = 45, PRESET_FAR_IN = 60;

    /** The table's fastest row: teleop's hold-RB boost on gamepad 2. */
    public double maxTableFlywheel() { return shooterTable.getMaxFlywheel(); }

    public void setShooter(Dist mode) {
        double d = mode == Dist.CLOSE ? PRESET_CLOSE_IN : mode == Dist.MID ? PRESET_MID_IN : mode == Dist.FAR ? PRESET_FAR_IN : 0;
        if (d > 0) {
            double vel = shooterTable.getFlywheelForDistance(d);
            flywheel.setTargetVelocity(vel);
            setHoodAngle(targetHoodAngle = hoodAngleForLaunch(shooterTable.getLaunchAngleForDistanceAndFlywheel(d, vel)));
            return;
        }
        flywheel.setTargetVelocity(mode.flywheelVel);
        setHoodAngle(targetHoodAngle = mode.hoodAngle);
    }

    public static boolean isRobotInZone() {
        return isRobotInZone(-2,0,-72,70,-72,-70) || isRobotInZone(50,0,72,22,72,-22);
    }

    public static boolean isRobotInZone(double x1, double y1, double x2, double y2, double x3, double y3) {
        //getting robot pose info
        double theta = ROBOT_POSITION.heading;
        double cosT = Math.cos(theta);
        double sinT = Math.sin(theta);
        double l = Globals.ROBOT_LENGTH;
        double w = Globals.ROBOT_WIDTH;
        double rx = ROBOT_POSITION.x;
        double ry = ROBOT_POSITION.y;

        //Four corners of robot - relative to robot
        double[][] corners = {
                {l/2, w/2}, {l/2, -w/2}, {-l/2, w/2}, {-l/2, -w/2}, {0, 0}
        };

        //Calculate triangle denom
        double denom = (y2 - y3) * (x1 - x3) + (x3 - x2) * (y1 - y3);

        //Transform the corners of robot to global coordinates and check weights
        for (double[] c : corners) {
            // Rotation + Translation of each corner
            double px = rx + (c[0] * cosT - c[1] * sinT);
            double py = ry + (c[0] * sinT + c[1] * cosT);

            // Barycentric weight calculation
            double w1 = ((y2 - y3) * (px - x3) + (x3 - x2) * (py - y3)) / denom;
            double w2 = ((y3 - y1) * (px - x3) + (x1 - x3) * (py - y3)) / denom;
            double w3 = 1.0 - w1 - w2;

            //none of the triangle areas are negative meaning robot is inside the triangle
            if (w1 >= 0 && w2 >= 0 && w3 >= 0) {
                return true;
            }
        }

        return false;
    }

    /** ShotLog row when a ball leaves: distance from the turret axis (where the solver measures from). */
    private void logShot() {
        if (!ShotLog.ENABLED) return;
        updateBallTarget();
        double c = Math.cos(ROBOT_POSITION.heading), sn = Math.sin(ROBOT_POSITION.heading);
        double ax = ROBOT_POSITION.x + ShotSolver.TURRET_OFFSET_X * c - ShotSolver.TURRET_OFFSET_Y * sn;
        double ay = ROBOT_POSITION.y + ShotSolver.TURRET_OFFSET_X * sn + ShotSolver.TURRET_OFFSET_Y * c;
        shotLog.update(flywheel.getTotalShots(), !blockerClosedNow(), Math.hypot(ballTarget.x - ax, ballTarget.y - ay),
                flywheel.getFilteredVelocity(), launchAngleNow(),
                ROBOT_GLOBAL_VELOCITY.x, ROBOT_GLOBAL_VELOCITY.y, ROBOT_GLOBAL_VELOCITY.heading);
    }

    public void predictGoal2AxisInterpolate() {
        updateBallTarget();
        double currFlywheelVel = flywheel.getFilteredVelocity();
        sotmReady = true;

        double initialDist = Math.hypot(ballTarget.x - ROBOT_POSITION.x, ballTarget.y - ROBOT_POSITION.y);
        double virtualX = ballTarget.x;
        double virtualY = ballTarget.y;
        minFlywheelVelocity = shooterTable.getFlywheelForDistance(initialDist);
        targetHoodAngle = shooterTable.getLaunchAngleForDistanceAndFlywheel(initialDist, currFlywheelVel);

        if (SOTM) {
            // Continuous at v = 0 (it reduces to the table from the turret's exit point), so no speed gate.
            ShotSolver.Shot shot = shotSolver.solve(SOTM_METHOD, ROBOT_POSITION, ROBOT_GLOBAL_VELOCITY,
                    robot.sensors.loopTime, flywheel.getRawVelocity(), turret.getAngle(), launchAngleNow(),
                    ballTarget, shooterTable, BallFlight.POLLEN);
            minFlywheelVelocity = shot.wheelTarget;
            sotmReady = shot.ready;
            targetHoodAngle = shot.launchAngle;

            Canvas canvas = TelemetryUtil.packet.fieldOverlay();
            canvas.setStroke(Globals.isRed ? "#ff4000" : "#0040ff");
            canvas.setStrokeWidth(2);
            canvas.strokeCircle(shot.virtualX, shot.virtualY, 2.5);
            TelemetryUtil.packet.put("Aim : SOTM method", shot.method);
            TelemetryUtil.packet.put("Aim : SOTM note", shot.note);
            TelemetryUtil.packet.put("Aim : SOTM solve (ms)", shot.solveMs);
            TelemetryUtil.packet.put("Aim : SOTM flight time (s)", shot.flightTime);
            TelemetryUtil.packet.put("Aim : SOTM speed scale", shot.speedScale);
            TelemetryUtil.packet.put("Aim : SOTM release in (s)", shot.releaseIn);
            TelemetryUtil.packet.put("Aim : SOTM ready", shot.ready);
            TelemetryUtil.packet.put("Aim : SOTM expected miss (in)", shot.expectedMiss);
            TelemetryUtil.packet.put("Aim : SOTM servo travel left (s)", shot.travel);
            TelemetryUtil.packet.put("Aim : SOTM wheel at release", shot.wheelAtRelease);
            TelemetryUtil.packet.put("Aim : target hood launch angle (deg)", Math.toDegrees(targetHoodAngle));
            targetHoodAngle = hoodAngleForLaunch(targetHoodAngle);
            turret.setAimTargetAngle(shot.turretAngle);
            return;
        }

        TelemetryUtil.packet.put("Aim : target hood launch angle (deg)", Math.toDegrees(targetHoodAngle));
        targetHoodAngle = hoodAngleForLaunch(targetHoodAngle);
        double virtualTurretAngle = Math.atan2(virtualY - ROBOT_POSITION.y, virtualX - ROBOT_POSITION.x);
        turret.setAimTargetAngle(Turret.fromFieldBearing(virtualTurretAngle, ROBOT_POSITION.heading));
    }
}
