package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Turret;

@TeleOp(name = "Turret Encoder Test", group = "test")
public class TurretEncoderTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        AnalogInput encoder = hardwareMap.tryGet(AnalogInput.class, Turret.ENCODER_NAME);
        if (encoder == null) {
            telemetry.addLine("No analog input named \"" + Turret.ENCODER_NAME + "\" in this config.");
            telemetry.addLine("Analog inputs in the config:");
            for (AnalogInput a : hardwareMap.getAll(AnalogInput.class)) {
                telemetry.addLine("  " + hardwareMap.getNamesOf(a));
            }
            telemetry.addLine("Set Turret.ENCODER_NAME to the right one.");
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addLine("The servos get no signal here, so the turret turns by hand.");
        telemetry.addLine("Point the turret straight ahead and press A to set zero.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;

        double zeroVolts = encoder.getVoltage();
        double lastVolts = zeroVolts;
        double minVolts = zeroVolts;
        double maxVolts = zeroVolts;
        int wraps = 0;
        boolean lastA = false;

        while (opModeIsActive()) {
            double volts = encoder.getVoltage();
            double range = Turret.ENCODER_MAX_VOLTS;
            if (volts - lastVolts < -range / 2) wraps++;
            if (volts - lastVolts > range / 2) wraps--;
            lastVolts = volts;
            minVolts = Math.min(minVolts, volts);
            maxVolts = Math.max(maxVolts, volts);

            if (gamepad1.a && !lastA) {
                zeroVolts = volts;
                wraps = 0;
            }
            lastA = gamepad1.a;
            if (gamepad1.b) {
                minVolts = volts;
                maxVolts = volts;
            }

            double encoderDeg = (volts + wraps * range - zeroVolts) / range * 360;
            double turretDeg = encoderDeg / Turret.ENCODER_TURNS_PER_TURRET_TURN;
            if (Turret.ENCODER_REVERSED) turretDeg = -turretDeg;

            telemetry.addData("volts", "%.3f", volts);
            telemetry.addData("zero volts (A to set)", "%.3f", zeroVolts);
            telemetry.addData("encoder turned (deg)", "%.1f", encoderDeg);
            telemetry.addData("turret angle (deg)", "%.1f", turretDeg);
            telemetry.addLine("clockwise from above should read positive");
            telemetry.addData("min / max volts (B to reset)", "%.3f / %.3f", minVolts, maxVolts);
            telemetry.addLine();
            telemetry.addData("ENCODER_ZERO_VOLTS", "%.3f", zeroVolts);
            telemetry.update();
        }
    }
}
