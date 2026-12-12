package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_POSITION;

import android.util.Log;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.ButtonToggle;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.Utils;
import org.firstinspires.ftc.teamcode.utils.Vector3;

import java.util.Locale;

@Config
@TeleOp(name = "Shooter Tester", group = "test")
public class ShooterTester extends LinearOpMode {
    // Field frame: (0, 0) is the field center, inches; heading in degrees.
    public static double START_X = 0;
    public static double START_Y = 0;
    public static double START_HEADING_DEG = 0;

    public static boolean RED_HIVE = false;
    public static int CELL_SIDE = 0; // +1 = +x cell, -1 = -x cell, 0 = whichever is nearer

    public static double FLYWHEEL_VELOCITY = 460;
    public static double HOOD_LAUNCH_DEG = 0;
    public static boolean TRACK_HIVE = false;
    public static double TURRET_DEG = 0;
    //public static boolean BLOCKER_OPEN = false;
    public static double INTAKE_ROLLER = Intake.rollerIntakePower;
    public static double INTAKE_TRANSFER = Intake.transferIntakePower;
    public static double SLOW_ROLLER = Intake.rollerSlowIntakePower;
    public static double SHOOT_ROLLER = Intake.rollerFeedPower;
    public static double SHOOT_TRANSFER = Intake.transferFeedPower;
    public static double FRONT_DOWN = Intake.intakePivotDownPosition;
    public static double FRONT_UP = Intake.intakePivotUpPosition;
    public static double BACK_DOWN = Intake.backPivotDownPos;
    public static double BACK_UP = Intake.backPivotUpPos;
    public static double LATCH_CLOSED = Shooter.latchBlockPos;
    public static double LATCH_OPEN = Shooter.latchOpenPos;
    public static boolean DRIVE = true;
    public static long STOP_BEFORE_LIFT_MS = 500;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Robot robot = new Robot(hardwareMap);
        robot.setStopChecker(this::isStopRequested);
        if (robot.shooter == null) {
            telemetry.addLine("The shooter is turned off in Robot.java (shooter = new Shooter(this) is commented out).");
            telemetry.addLine("Turn it back on to use this tester.");
            telemetry.update();
            waitForStart();
            return;
        }
        Shooter shooter = robot.shooter;
        shooter.setManual(true);
        robot.intake.transferOnIntake = true;
        robot.intake.manualPivots = true;
        ButtonToggle intakeOnToggle = new ButtonToggle();
        ButtonToggle bumpers1 = new ButtonToggle();
        ButtonToggle pivot1 = new ButtonToggle();
        ButtonToggle pivot2 = new ButtonToggle();
        ButtonToggle flower1 = new ButtonToggle();
        ButtonToggle flower2 = new ButtonToggle();
        ButtonToggle alliance1 = new ButtonToggle();
        ButtonToggle transferUp1 = new ButtonToggle();
        ButtonToggle latchUp1 = new ButtonToggle();
        ButtonToggle latchDown1 = new ButtonToggle();
        ButtonToggle preset1 = new ButtonToggle();
        ButtonToggle preset2 = new ButtonToggle();
        ButtonToggle preset3 = new ButtonToggle();
        ButtonToggle preset1b = new ButtonToggle();
        ButtonToggle preset2b = new ButtonToggle();
        ButtonToggle preset3b = new ButtonToggle();
        ButtonToggle noTrack2 = new ButtonToggle();
        ButtonToggle track2 = new ButtonToggle();

        loadTuning();
        while (opModeInInit()) {
            syncTuning();
            robot.drivetrain.setPoseEstimate(startPose());
            shooter.targetOverride = selectedCell(RED_HIVE, CELL_SIDE);
            robot.update();
            telemetry.addLine("Shooter Tester. Keep the robot still: odometry is zeroed at init.");
            telemetry.addLine("Place it at START_X / START_Y / START_HEADING_DEG (field center = 0, 0).");
            telemetry.addLine("After START, flywheel follows Dashboard FLYWHEEL_VELOCITY (0 stops).");
            telemetry.addLine("Dashboard RED_HIVE selects alliance. CELL_SIDE: -1 = -X, 0 = nearest, 1 = +X.");
            telemetry.addLine("GP1  LB: full / slow intake   hold LT: reverse   hold RB: shoot   RT: intakes up / down");
            telemetry.addLine("GP1  A: flower   X / Y / B: presets 1 / 2 / 3 (press again = back to Dashboard speed)");
            telemetry.addLine("GP1  both bumpers: reset pose to start   dpad left: swap alliance");
            telemetry.addLine("GP1  dpad right: transfer power +0.05   dpad up / down: latch closed +/- 0.01");
            telemetry.addLine("GP2  X: no turret tracking   Y: turret tracking   A: flower   LB: intakes up / down   hold RB: reverse");
            telemetry.addLine("GP2  dpad left / up / right: presets 1 / 2 / 3");
            telemetry.addData("start pose", startPose());
            telemetry.update();
        }

        String lastLog = "";
        boolean blockerUp = false;
        boolean intakeOn = false;
        boolean lbUsed = false;
        boolean lbUndo = false, undoLbUsed = false;
        Shooter.Dist preset = null;
        double presetFromVel = FLYWHEEL_VELOCITY, presetFromHood = HOOD_LAUNCH_DEG;
        long pressedAt = 0, gateUpAt = 0;
        while (opModeIsActive()) {
            syncTuning();
            boolean bothBumpers = gamepad1.left_bumper && gamepad1.right_bumper;
            if (bumpers1.isClicked(bothBumpers)) {
                robot.drivetrain.setPoseEstimate(startPose());
                if (lbUndo) {
                    intakeOn = !intakeOn;
                    lbUsed = undoLbUsed;
                    robot.intake.transferOnIntake = intakeOn;
                    robot.intake.slowIntake = !intakeOn;
                    lbUndo = false;
                }
            }
            boolean tuned = false;
            if (alliance1.isClicked(gamepad1.dpad_left)) {
                RED_HIVE = !RED_HIVE;
                tuned = true;
            }
            boolean pivotA = pivot1.isClicked(gamepad1.right_trigger > 0.2);
            boolean pivotB = pivot2.isClicked(gamepad2.left_bumper);
            if (pivotA || pivotB) robot.intake.pivotsUp = !robot.intake.pivotsUp;
            boolean flowerA = flower1.isClicked(gamepad1.a && !gamepad1.start);
            boolean flowerB = flower2.isClicked(gamepad2.a && !gamepad2.start);
            if (flowerA || flowerB) robot.intake.toggleFlower();
            if (transferUp1.isClicked(gamepad1.dpad_right)) {
                INTAKE_TRANSFER = Math.min(1, Math.round((INTAKE_TRANSFER + 0.05) * 100) / 100.0);
                tuned = true;
            }
            if (latchUp1.isClicked(gamepad1.dpad_up)) {
                LATCH_CLOSED = Math.min(1, Math.round((LATCH_CLOSED + 0.01) * 100) / 100.0);
                tuned = true;
            }
            if (latchDown1.isClicked(gamepad1.dpad_down)) {
                LATCH_CLOSED = Math.max(0, Math.round((LATCH_CLOSED - 0.01) * 100) / 100.0);
                tuned = true;
            }
            if (noTrack2.isClicked(gamepad2.x)) {
                TRACK_HIVE = false;
                tuned = true;
            }
            if (track2.isClicked(gamepad2.y)) {
                TRACK_HIVE = true;
                tuned = true;
            }
            if (tuned) {
                syncTuning();
                FtcDashboard.getInstance().updateConfig();
            }
            if (intakeOnToggle.isClicked(gamepad1.left_bumper) && !gamepad1.right_bumper) {
                undoLbUsed = lbUsed;
                intakeOn = !intakeOn;
                lbUsed = true;
                lbUndo = true;
                robot.intake.transferOnIntake = intakeOn;
                robot.intake.slowIntake = !intakeOn;
            }
            if (!gamepad1.left_bumper) lbUndo = false;
            boolean p1a = preset1.isClicked(gamepad1.x);
            boolean p1b = preset1b.isClicked(gamepad2.dpad_left);
            boolean p2a = preset2.isClicked(gamepad1.y);
            boolean p2b = preset2b.isClicked(gamepad2.dpad_up);
            boolean p3a = preset3.isClicked(gamepad1.b && !gamepad1.start);
            boolean p3b = preset3b.isClicked(gamepad2.dpad_right);
            Shooter.Dist picked = p1a || p1b ? Shooter.Dist.CLOSE
                    : p2a || p2b ? Shooter.Dist.MID
                    : p3a || p3b ? Shooter.Dist.FAR : null;
            if (picked != null) {
                preset = preset == picked ? null : picked;
                presetFromVel = FLYWHEEL_VELOCITY;
                presetFromHood = HOOD_LAUNCH_DEG;
            }
            if (preset != null && (FLYWHEEL_VELOCITY != presetFromVel || HOOD_LAUNCH_DEG != presetFromHood)) preset = null;
            boolean feeding = intakeOn;
            double intakePower = feeding ? Utils.minMaxClip(Intake.rollerIntakePower, -1, 1) : 0;
            boolean reverse = gamepad1.left_trigger > 0.2 || gamepad2.right_bumper;
            boolean openBlocker = gamepad1.right_bumper && !gamepad1.left_bumper && !reverse;
            long now = System.currentTimeMillis();
            if (!openBlocker) pressedAt = 0;
            else if (pressedAt == 0) pressedAt = now;
            boolean waited = openBlocker && now - pressedAt >= STOP_BEFORE_LIFT_MS;

            boolean redHive = RED_HIVE;
            Vector3 cell = selectedCell(redHive, CELL_SIDE);
            shooter.targetOverride = cell;
            shooter.turretTrackInManual = TRACK_HIVE;
            if (!TRACK_HIVE) shooter.turret.setTargetAngle(Math.toRadians(TURRET_DEG));

            double hoodServo = Utils.minMaxClip(
                    (Math.toRadians(HOOD_LAUNCH_DEG) - Shooter.hoodSweep) * Shooter.hoodGearRatio, 0, 1.6);
            if (preset != null) {
                shooter.setShooter(preset);
            } else {
                shooter.flywheel.setTargetVelocity(FLYWHEEL_VELOCITY);
                shooter.setHoodAngle(hoodServo);
            }
            shooter.setShooterBlocker(!openBlocker);
            if (!openBlocker) {
                blockerUp = false;
                gateUpAt = 0;
            }
            else if (waited && shooter.flywheelBlocker.inPosition()) {
                if (gateUpAt == 0) gateUpAt = now;
                if (now - gateUpAt >= Shooter.GATE_UP_WAIT_MS) blockerUp = true;
            }
            double rollerNow = 0, transferNow = 0;
            if (robot.intake.state != Intake.State.FLOWER) {
                if (reverse) {
                    rollerNow = -Intake.EJECT_POWER;
                    transferNow = -Intake.EJECT_POWER;
                    robot.intake.eject();
                }
                else if (openBlocker && blockerUp) {
                    rollerNow = Utils.minMaxClip(Intake.rollerFeedPower, -1, 1);
                    transferNow = Utils.minMaxClip(Intake.transferFeedPower, -1, 1);
                    robot.intake.feed(rollerNow, transferNow);
                }
                else if (openBlocker && feeding) {
                    rollerNow = intakePower;
                    robot.intake.feed(intakePower, 0);
                }
                else if (openBlocker) robot.intake.stop();
                else if (feeding || lbUsed) {
                    rollerNow = robot.intake.slowIntake ? Intake.rollerSlowIntakePower : Intake.rollerIntakePower;
                    transferNow = robot.intake.transferOnIntake ? Intake.transferIntakePower : 0;
                    robot.intake.intake();
                }
                else robot.intake.stop();
            }
            if (DRIVE) robot.drivetrain.drive(gamepad1);

            robot.update();

            double dist = Math.hypot(cell.x - ROBOT_POSITION.x, cell.y - ROBOT_POSITION.y);
            double vel = shooter.flywheel.getFilteredVelocity();
            double battery = robot.sensors.getVoltage();

            TelemetryUtil.packet.put("ShooterTester : actual vel", vel);
            telemetry.addData("target cell", "%s hive, %s side  (%.1f, %.1f)", redHive ? "RED" : "BLUE",
                    cell.x >= 0 ? "+x" : "-x", cell.x, cell.y);
            telemetry.addData("DISTANCE to cell (in)", "%.1f", dist);
            telemetry.addData("pose", ROBOT_POSITION);
            telemetry.addData("hood launch (deg)", "%.1f  (servo %.3f)", HOOD_LAUNCH_DEG, hoodServo);
            telemetry.addData("turret (deg)", "%.1f / %.1f%s", Math.toDegrees(shooter.turret.getAngle()),
                    Math.toDegrees(shooter.turret.getTargetAngle()), shooter.turret.atLimit() ? "  AT LIMIT" : "");
            telemetry.addData("shots detected", shooter.flywheel.getTotalShots());
            telemetry.addData("battery (V)", "%.2f", battery);
            telemetry.addData("last logged", lastLog);
            telemetry.addData("intakes (RT)", robot.intake.pivotsUp ? "up" : "down");
            telemetry.addData("preset", preset == null ? "Dashboard FLYWHEEL_VELOCITY / HOOD" : preset);
            telemetry.addData("intake on (LB)", intakeOn);
            telemetry.addData("feeding", feeding);
            telemetry.addData("intake power", "%.2f", rollerNow);
            telemetry.addData("transfer power", "%.2f", transferNow);
            telemetry.addData("blocker (RB shoot)", openBlocker ? "open" : "closed");
            telemetry.addData("blocker closed / open pos", "%.2f / %.2f", Shooter.latchBlockPos, Shooter.latchOpenPos);
            telemetry.update();
        }
    }

    private final double[] last = new double[11];

    private void loadTuning() {
        INTAKE_ROLLER = Intake.rollerIntakePower;
        last[0] = INTAKE_ROLLER;
        INTAKE_TRANSFER = Intake.transferIntakePower;
        last[1] = INTAKE_TRANSFER;
        SLOW_ROLLER = Intake.rollerSlowIntakePower;
        last[2] = SLOW_ROLLER;
        SHOOT_ROLLER = Intake.rollerFeedPower;
        last[3] = SHOOT_ROLLER;
        SHOOT_TRANSFER = Intake.transferFeedPower;
        last[4] = SHOOT_TRANSFER;
        FRONT_DOWN = Intake.intakePivotDownPosition;
        last[5] = FRONT_DOWN;
        FRONT_UP = Intake.intakePivotUpPosition;
        last[6] = FRONT_UP;
        BACK_DOWN = Intake.backPivotDownPos;
        last[7] = BACK_DOWN;
        BACK_UP = Intake.backPivotUpPos;
        last[8] = BACK_UP;
        LATCH_CLOSED = Shooter.latchBlockPos;
        last[9] = LATCH_CLOSED;
        LATCH_OPEN = Shooter.latchOpenPos;
        last[10] = LATCH_OPEN;
        FtcDashboard.getInstance().updateConfig();
    }

    private void syncTuning() {
        boolean pulled = false;
        if (INTAKE_ROLLER != last[0]) Intake.rollerIntakePower = INTAKE_ROLLER;
        else if (INTAKE_ROLLER != Intake.rollerIntakePower) {
            INTAKE_ROLLER = Intake.rollerIntakePower;
            pulled = true;
        }
        last[0] = INTAKE_ROLLER;
        if (INTAKE_TRANSFER != last[1]) Intake.transferIntakePower = INTAKE_TRANSFER;
        else if (INTAKE_TRANSFER != Intake.transferIntakePower) {
            INTAKE_TRANSFER = Intake.transferIntakePower;
            pulled = true;
        }
        last[1] = INTAKE_TRANSFER;
        if (SLOW_ROLLER != last[2]) Intake.rollerSlowIntakePower = SLOW_ROLLER;
        else if (SLOW_ROLLER != Intake.rollerSlowIntakePower) {
            SLOW_ROLLER = Intake.rollerSlowIntakePower;
            pulled = true;
        }
        last[2] = SLOW_ROLLER;
        if (SHOOT_ROLLER != last[3]) Intake.rollerFeedPower = SHOOT_ROLLER;
        else if (SHOOT_ROLLER != Intake.rollerFeedPower) {
            SHOOT_ROLLER = Intake.rollerFeedPower;
            pulled = true;
        }
        last[3] = SHOOT_ROLLER;
        if (SHOOT_TRANSFER != last[4]) Intake.transferFeedPower = SHOOT_TRANSFER;
        else if (SHOOT_TRANSFER != Intake.transferFeedPower) {
            SHOOT_TRANSFER = Intake.transferFeedPower;
            pulled = true;
        }
        last[4] = SHOOT_TRANSFER;
        if (FRONT_DOWN != last[5]) Intake.intakePivotDownPosition = FRONT_DOWN;
        else if (FRONT_DOWN != Intake.intakePivotDownPosition) {
            FRONT_DOWN = Intake.intakePivotDownPosition;
            pulled = true;
        }
        last[5] = FRONT_DOWN;
        if (FRONT_UP != last[6]) Intake.intakePivotUpPosition = FRONT_UP;
        else if (FRONT_UP != Intake.intakePivotUpPosition) {
            FRONT_UP = Intake.intakePivotUpPosition;
            pulled = true;
        }
        last[6] = FRONT_UP;
        if (BACK_DOWN != last[7]) Intake.backPivotDownPos = BACK_DOWN;
        else if (BACK_DOWN != Intake.backPivotDownPos) {
            BACK_DOWN = Intake.backPivotDownPos;
            pulled = true;
        }
        last[7] = BACK_DOWN;
        if (BACK_UP != last[8]) Intake.backPivotUpPos = BACK_UP;
        else if (BACK_UP != Intake.backPivotUpPos) {
            BACK_UP = Intake.backPivotUpPos;
            pulled = true;
        }
        last[8] = BACK_UP;
        if (LATCH_CLOSED != last[9]) Shooter.latchBlockPos = LATCH_CLOSED;
        else if (LATCH_CLOSED != Shooter.latchBlockPos) {
            LATCH_CLOSED = Shooter.latchBlockPos;
            pulled = true;
        }
        last[9] = LATCH_CLOSED;
        if (LATCH_OPEN != last[10]) Shooter.latchOpenPos = LATCH_OPEN;
        else if (LATCH_OPEN != Shooter.latchOpenPos) {
            LATCH_OPEN = Shooter.latchOpenPos;
            pulled = true;
        }
        last[10] = LATCH_OPEN;
        if (pulled) FtcDashboard.getInstance().updateConfig();
    }

    private static Pose2d startPose() {
        return new Pose2d(START_X, START_Y, Math.toRadians(START_HEADING_DEG));
    }

    private static Vector3 selectedCell(boolean redHive, int cellSide) {
        return cellSide == 0 ? BiobuzzField.nearestHiveCell(redHive, ROBOT_POSITION)
                : BiobuzzField.hiveCell(redHive, cellSide);
    }

    private static String logShot(boolean made, double dist, double targetVel, double vel, double battery) {
        String line = String.format(Locale.US, "%s,dist=%.1f,targetVel=%.0f,actualVel=%.0f,hoodDeg=%.1f,battery=%.2f",
                made ? "MADE" : "MISSED", dist, targetVel, vel, HOOD_LAUNCH_DEG, battery);
        Log.i("ShotLog", line);
        return line;
    }
}
