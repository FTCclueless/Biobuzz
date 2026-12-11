package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.ButtonToggle;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.RunMode;

/** Runs the real Intake states, so powers and pivot positions are the match ones: tune them in Dashboard > Intake. */
@Config
@TeleOp(name = "Intake Tester", group = "test")
public class IntakeTester extends LinearOpMode {
    /** Off = keep running against the 4th ball, to read its stall current. On = stop and lift when full, as in a match. */
    public static boolean STOP_WHEN_FULL = false;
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

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Robot robot = new Robot(hardwareMap);
        robot.setStopChecker(this::isStopRequested);
        Intake intake = robot.intake;
        intake.readEntranceSensors = true;
        intake.transferOnIntake = true; // as teleop's LB

        telemetry.addLine("Intake Tester: same powers and pivot positions as teleop, set in Dashboard > Intake");
        telemetry.addLine("GP1  LB: full / slow intake   hold LT: reverse   hold RB: shoot (flywheel off here)   RT: intakes up / down");
        telemetry.addLine("GP1  A: flower   dpad right: transfer power +0.05   dpad up / down: latch closed +/- 0.01");
        telemetry.addLine("GP2  A: flower   LB: intakes up / down   hold RB: reverse");
        telemetry.update();
        ButtonToggle intakeOnToggle = new ButtonToggle();
        ButtonToggle pivot1 = new ButtonToggle();
        ButtonToggle pivot2 = new ButtonToggle();
        ButtonToggle flower1 = new ButtonToggle();
        ButtonToggle flower2 = new ButtonToggle();
        ButtonToggle transferUp1 = new ButtonToggle();
        ButtonToggle latchUp1 = new ButtonToggle();
        ButtonToggle latchDown1 = new ButtonToggle();
        boolean intakeOn = false;
        boolean lbUsed = false;
        boolean lbChord = false;
        loadTuning();
        while (opModeInInit()) syncTuning();

        while (opModeIsActive()) {
            syncTuning();
            intake.stopWhenFull = STOP_WHEN_FULL;
            if (gamepad1.left_bumper && gamepad1.right_bumper) lbChord = true;
            if (intakeOnToggle.isReleased(gamepad1.left_bumper)) {
                if (!lbChord) {
                    intakeOn = !intakeOn;
                    lbUsed = true;
                    intake.transferOnIntake = intakeOn;
                    intake.slowIntake = !intakeOn;
                }
                lbChord = false;
            }
            boolean pivotA = pivot1.isClicked(gamepad1.right_trigger > 0.2);
            boolean pivotB = pivot2.isClicked(gamepad2.left_bumper);
            if (pivotA || pivotB) intake.pivotsUp = !intake.pivotsUp;
            boolean flowerA = flower1.isClicked(gamepad1.a && !gamepad1.start);
            boolean flowerB = flower2.isClicked(gamepad2.a && !gamepad2.start);
            if (flowerA || flowerB) intake.toggleFlower();
            boolean tuned = false;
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
            if (tuned) {
                syncTuning();
                FtcDashboard.getInstance().updateConfig();
            }
            boolean reverse = gamepad1.left_trigger > 0.2 || gamepad2.right_bumper;
            boolean shoot = gamepad1.right_bumper && !gamepad1.left_bumper && !reverse;
            if (intake.state != Intake.State.FLOWER) {
                if (reverse) intake.eject();
                else if (shoot && robot.shooter != null) robot.shooter.manualShoot();
                else if (intakeOn || lbUsed) intake.intake();
                else intake.stop();
            }
            if (DRIVE) robot.drivetrain.drive(gamepad1);

            robot.update();

            telemetry.addData("intake on (LB)", intakeOn);
            telemetry.addData("intakes (RT)", intake.pivotsUp ? "up" : "down when running");
            telemetry.addData("state", intake.state);
            telemetry.addData("sides down", intake.sidesDown());
            telemetry.addData("motor power", "%.2f", intake.intakeMotor.getPower());
            telemetry.addData("transfer power", "%.2f", intake.transferMotor.getPower());
            telemetry.addData("pivot front / back", "%.3f / %.3f", intake.frontPivot.getTargetPos(), intake.backPivot.getTargetPos());
            for (Intake.Side s : Intake.Side.values()) {
                telemetry.addData(s + " sensor", "%s  %.2f cm  %s", intake.isBallPresent(s) ? "BALL" : "----",
                        intake.getSensorDistanceCm(s), intake.getBallColor(s));
            }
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
}
