package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.utils.ButtonToggle;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.RunMode;

@Config
@TeleOp(name = "Intake Tester", group = "test")
public class IntakeTester extends LinearOpMode {
    public static boolean POSITION_FRONT_DOWN = true;
    public static double INTAKE_POWER = 1;
    public static double TRANSFER_POWER = 1;
    public static double FRONT_DOWN_POS = Intake.intakePivotDownPosition;
    public static double FRONT_UP_POS = Intake.intakePivotUpPosition;
    public static double BACK_DOWN_POS = Intake.backPivotDownPos;
    public static double BACK_UP_POS = Intake.backPivotUpPos;
    public static boolean DRIVE = true;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Robot robot = new Robot(hardwareMap);
        robot.setStopChecker(this::isStopRequested);
        //robot.shooter.setManual(true);
        Intake intake = robot.intake;
        intake.readEntranceSensors = true;

        telemetry.addLine("Intake Tester: set values in Dashboard > IntakeTester");
        telemetry.addLine("Raw hardware control, no intake logic. Ball counting still runs.");
        telemetry.addLine("LB: intake on/off   RB: switch intake side   hold RT: transfer to shooter   hold X: reverse");
        telemetry.update();
        ButtonToggle intakeOnToggle = new ButtonToggle();
        ButtonToggle sideToggle = new ButtonToggle();
        boolean intakeOn = false;
        intake.overridePivotSide = true;
        waitForStart();
        FRONT_DOWN_POS = Intake.intakePivotDownPosition;
        FRONT_UP_POS = Intake.intakePivotUpPosition;
        BACK_DOWN_POS = Intake.backPivotDownPos;
        BACK_UP_POS = Intake.backPivotUpPos;
        double lastFrontDown = FRONT_DOWN_POS, lastFrontUp = FRONT_UP_POS, lastBackDown = BACK_DOWN_POS, lastBackUp = BACK_UP_POS;

        while (opModeIsActive()) {
            intake.state = Intake.State.TEST;
            if (intakeOnToggle.isClicked(gamepad1.left_bumper)) intakeOn = !intakeOn;
            if (sideToggle.isClicked(gamepad1.right_bumper)) POSITION_FRONT_DOWN = !POSITION_FRONT_DOWN;
            intake.pivotSideFront = POSITION_FRONT_DOWN;
            if (FRONT_DOWN_POS != lastFrontDown) Intake.intakePivotDownPosition = FRONT_DOWN_POS;
            FRONT_DOWN_POS = lastFrontDown = Intake.intakePivotDownPosition;
            if (FRONT_UP_POS != lastFrontUp) Intake.intakePivotUpPosition = FRONT_UP_POS;
            FRONT_UP_POS = lastFrontUp = Intake.intakePivotUpPosition;
            if (BACK_DOWN_POS != lastBackDown) Intake.backPivotDownPos = BACK_DOWN_POS;
            BACK_DOWN_POS = lastBackDown = Intake.backPivotDownPos;
            if (BACK_UP_POS != lastBackUp) Intake.backPivotUpPos = BACK_UP_POS;
            BACK_UP_POS = lastBackUp = Intake.backPivotUpPos;
            boolean shooting = gamepad1.right_trigger > 0.2;
            double power = gamepad1.x ? -INTAKE_POWER : intakeOn ? INTAKE_POWER : 0;
            double transferPow = gamepad1.x ? -TRANSFER_POWER : intakeOn || shooting ? TRANSFER_POWER : 0;
            intake.intakeMotor.setTargetPower(power);
            intake.transferMotor.setTargetPower(transferPow);
            intake.pivotDown(intakeOn);

            //intake.pivot.setTargetAngle(pivot);
            if (DRIVE) robot.drivetrain.drive(gamepad1);

            robot.update();

            telemetry.addData("intake on (LB)", intakeOn);
            telemetry.addData("intake side (RB)", intake.pivotSideFront ? "front" : "back");
            telemetry.addData("motor power", "%.2f", power);
            telemetry.addData("transfer power", "%.2f", transferPow);

            /*telemetry.addData("pivot angle", "%.3f  (up %.3f, down %.3f)", pivot,
                    Intake.intakePivotUpPosition, Intake.intakePivotDownPosition);*/
            //telemetry.addData("balls held", intake.getBallCount());
            for (Intake.Side s : Intake.Side.values()) {
                telemetry.addData(s + " sensor", "%s  %.2f cm  %s", intake.isBallPresent(s) ? "BALL" : "----",
                        intake.getSensorDistanceCm(s), intake.getBallColor(s));
            }
            telemetry.update();
        }
    }
}
