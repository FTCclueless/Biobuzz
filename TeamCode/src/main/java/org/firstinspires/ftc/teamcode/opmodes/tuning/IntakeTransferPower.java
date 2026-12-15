package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
@TeleOp(name = "Intake Transfer Power", group = "test")
public class IntakeTransferPower extends LinearOpMode {
    public static double INTAKE = 0;
    public static double TRANSFER = 0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        DcMotorEx intake = hardwareMap.get(DcMotorEx.class, "intake");
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        telemetry.addLine("set INTAKE and TRANSFER (-1 to 1) in Dashboard > IntakeTransferPower");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            double i = Range.clip(INTAKE, -1, 1);
            double t = Range.clip(TRANSFER, -1, 1);
            intake.setPower(i);
            transfer.setPower(t);
            telemetry.addData("intake power", "%.2f", i);
            telemetry.addData("transfer power", "%.2f", t);
            telemetry.addData("intake amps", "%.2f", intake.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("transfer amps", "%.2f", transfer.getCurrent(CurrentUnit.AMPS));
            telemetry.update();
        }

        intake.setPower(0);
        transfer.setPower(0);
    }
}
