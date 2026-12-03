package org.firstinspires.ftc.teamcode.opmodes.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.subsystems.shooter.Turret;

/**
 * Finds a turret servo that fights the others. Writes straight to the SDK (no nPriorityServo, no
 * AsyncWriter), with the same names, reversal and zero as Turret, and lets each servo be powered
 * on or off on its own.
 *
 * 1. One servo on at a time: D-pad up should turn the turret the SAME way for all three.
 *    One that turns the other way has the wrong SERVO_REVERSED entry (or is programmed reversed).
 * 2. All turning the same way but two together buzz, stall or get hot at rest: a horn is a spline
 *    tooth off, or one Axon is programmed to a different range. Re-seat that horn / reprogram it.
 * 3. Check the hub/port and PWM range lines: they should all match.
 */
@TeleOp(name = "Turret Servo Test", group = "test")
public class TurretServoTest extends LinearOpMode {
    @Override
    public void runOpMode() {
        int n = Turret.SERVO_NAMES.length;
        Servo[] servos = new Servo[n];
        boolean[] on = new boolean[n];
        for (int i = 0; i < n; i++) {
            servos[i] = hardwareMap.get(Servo.class, Turret.SERVO_NAMES[i]);
            // Start limp so nothing fights before you choose what to power
            if (servos[i] instanceof PwmControl) ((PwmControl) servos[i]).setPwmDisable();
        }
        AnalogInput encoder = hardwareMap.tryGet(AnalogInput.class, Turret.ENCODER_NAME);

        telemetry.addLine("All turret servos are limp. Press start, then:");
        telemetry.addLine("A / B / X = power turret1 / turret2 / turret3 on or off, Y = all off");
        telemetry.addLine("D-pad up/down = move 0.01, hold right bumper for 0.05, left bumper = back to zero");
        telemetry.update();
        waitForStart();

        double position = Turret.ZERO_POSITION;
        boolean[] last = new boolean[7];

        while (opModeIsActive()) {
            boolean[] now = {gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y,
                    gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.left_bumper};
            boolean[] pressed = new boolean[now.length];
            for (int i = 0; i < now.length; i++) pressed[i] = now[i] && !last[i];
            last = now;

            for (int i = 0; i < Math.min(n, 3); i++) if (pressed[i]) on[i] = !on[i];
            if (pressed[3]) java.util.Arrays.fill(on, false);
            double step = gamepad1.right_bumper ? 0.05 : 0.01;
            if (pressed[4]) position += step;
            if (pressed[5]) position -= step;
            if (pressed[6]) position = Turret.ZERO_POSITION;
            position = Math.max(0, Math.min(Turret.MAX_POSITION, position));

            telemetry.addData("shared position", "%.3f  (zero %.3f)", position, Turret.ZERO_POSITION);
            telemetry.addData("turret angle from servos (deg)", "%.1f",
                    Math.toDegrees((position - Turret.ZERO_POSITION) / Turret.POSITION_PER_RADIAN));
            if (encoder != null) telemetry.addData("encoder volts", "%.3f", encoder.getVoltage());

            String firstRange = null, firstHub = null;
            boolean rangesDiffer = false, hubsDiffer = false;
            for (int i = 0; i < n; i++) {
                // Same mirror nPriorityServo applies to a reversed servo
                double written = Turret.SERVO_REVERSED[i] ? 1 - position : position;
                if (on[i]) {
                    if (servos[i] instanceof PwmControl) ((PwmControl) servos[i]).setPwmEnable();
                    servos[i].setPosition(written);
                } else if (servos[i] instanceof PwmControl) {
                    ((PwmControl) servos[i]).setPwmDisable();
                }

                String range = "?";
                if (servos[i] instanceof PwmControl) {
                    PwmControl.PwmRange r = ((PwmControl) servos[i]).getPwmRange();
                    range = String.format("%.0f-%.0f us", r.usPulseLower, r.usPulseUpper);
                }
                String info = servos[i].getConnectionInfo();
                String hub = info.replaceAll("(?i)port\\s*\\d+", "");
                if (firstRange == null) { firstRange = range; firstHub = hub; }
                rangesDiffer |= !range.equals(firstRange);
                hubsDiffer |= !hub.equals(firstHub);

                telemetry.addLine(String.format("%s %s%s  writes %.3f", Turret.SERVO_NAMES[i],
                        on[i] ? "ON " : "off", Turret.SERVO_REVERSED[i] ? " (reversed)" : "", written));
                telemetry.addLine("    " + info + " | PWM " + range
                        + " | direction " + servos[i].getDirection());
            }
            if (rangesDiffer) telemetry.addLine("!! PWM ranges differ: the same position is a different angle");
            if (hubsDiffer) telemetry.addLine("!! Servos are on different hubs: in the real code the RS485 one is"
                    + " written later by AsyncWriter, so it lags the others while moving");
            telemetry.update();
        }
    }
}
