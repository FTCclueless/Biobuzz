package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.utils.ButtonToggle;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.RunMode;

/** Runs the real Intake states, so powers and pivot positions are the match ones: tune them in Dashboard > Intake. */
@Config
@TeleOp(name = "Intake Tester", group = "test")
public class IntakeTester extends LinearOpMode {
    /** Off = keep running against the 4th ball, to read its stall current. On = stop and lift when full, as in a match. */
    public static boolean STOP_WHEN_FULL = false;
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
        telemetry.addLine("LB: full / slow intake   B: both intakes up / down   hold RT: shoot (flywheel off here)   hold LT: reverse");
        telemetry.update();
        ButtonToggle intakeOnToggle = new ButtonToggle();
        ButtonToggle sideToggle = new ButtonToggle();
        boolean intakeOn = false;
        boolean lbUsed = false;
        waitForStart();

        while (opModeIsActive()) {
            intake.stopWhenFull = STOP_WHEN_FULL;
            if (intakeOnToggle.isClicked(gamepad1.left_bumper)) {
                intakeOn = !intakeOn;
                lbUsed = true;
                robot.intake.transferOnIntake = intakeOn;
                robot.intake.slowIntake = !intakeOn;
            }
            if (sideToggle.isClicked(gamepad1.b)) intake.pivotsUp = !intake.pivotsUp;
            if (gamepad1.left_trigger > 0.2) intake.eject();
            else if (gamepad1.right_trigger > 0.2 && robot.shooter != null) robot.shooter.manualShoot();
            else if (intakeOn || lbUsed) intake.intake();
            else intake.stop();
            if (DRIVE) robot.drivetrain.drive(gamepad1);

            robot.update();

            telemetry.addData("intake on (LB)", intakeOn);
            telemetry.addData("intakes (B)", intake.pivotsUp ? "up" : "down when running");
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
}
