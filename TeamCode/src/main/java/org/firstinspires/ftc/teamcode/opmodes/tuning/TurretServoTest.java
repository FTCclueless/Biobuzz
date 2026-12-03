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
 * 4. D-pad right = auto check with the turret encoder: drives each servo ALONE (the others limp)
 *    across zero +/- CHECK_STEP and reports how far the turret moved and where it sat, per servo.
 *    Wrong sign = wrong SERVO_REVERSED; an offset from turret1 = the servos disagree on where
 *    "zero" is (horn a tooth off / different Axon programming), so together they fight.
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
        telemetry.addLine("D-pad right = auto check each servo alone against the encoder");
        telemetry.update();
        waitForStart();

        double position = Turret.ZERO_POSITION;
        boolean[] last = new boolean[8];
        java.util.List<String> report = new java.util.ArrayList<>();

        while (opModeIsActive()) {
            boolean[] now = {gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y,
                    gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.left_bumper, gamepad1.dpad_right};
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
            if (pressed[7]) {
                java.util.Arrays.fill(on, false);
                report = autoCheck(servos, encoder);
            }
            for (String line : report) telemetry.addLine(line);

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

    public static double CHECK_STEP = 0.05;     // servo position each side of zero (~16 deg)
    public static long SETTLE_MS = 700;         // one servo back-drives the two limp ones, so give it time
    public static double OFFSET_WARN_DEG = 3;

    private java.util.List<String> autoCheck(Servo[] servos, AnalogInput encoder) {
        java.util.List<String> out = new java.util.ArrayList<>();
        if (encoder == null) {
            out.add("!! No " + Turret.ENCODER_NAME + " in config: auto check needs it");
            return out;
        }
        int n = servos.length;
        double expected = Math.toDegrees(2 * CHECK_STEP / Turret.POSITION_PER_RADIAN);
        double[] sweep = new double[n], mid = new double[n];
        for (int i = 0; i < n && opModeIsActive(); i++) {
            for (int j = 0; j < n; j++) setPwm(servos[j], j == i);
            telemetry.addLine("Auto check: " + Turret.SERVO_NAMES[i] + " alone...");
            telemetry.update();
            // Visit zero first so every servo approaches lo and hi from the same side (same backlash)
            moveAndRead(servos[i], i, Turret.ZERO_POSITION, encoder);
            double lo = moveAndRead(servos[i], i, Turret.ZERO_POSITION - CHECK_STEP, encoder);
            double hi = moveAndRead(servos[i], i, Turret.ZERO_POSITION + CHECK_STEP, encoder);
            sweep[i] = wrapDeg(hi - lo);
            mid[i] = lo + sweep[i] / 2;
        }
        for (Servo s : servos) setPwm(s, false);

        out.add(String.format("AUTO CHECK (expect sweep +%.1f deg each)", expected));
        for (int i = 0; i < n; i++) {
            double offset = wrapDeg(mid[i] - mid[0]);
            out.add(String.format("  %s: sweep %+.1f deg, offset vs %s %+.1f deg",
                    Turret.SERVO_NAMES[i], sweep[i], Turret.SERVO_NAMES[0], offset));
            if (sweep[i] < 0) out.add("    !! BACKWARDS: flip its SERVO_REVERSED"
                    + " (if ALL are backwards, ENCODER_REVERSED is wrong instead)");
            else if (sweep[i] < 0.5 * expected) out.add("    !! barely moves: stripped/loose horn or bound up");
            if (Math.abs(offset) > OFFSET_WARN_DEG) out.add("    !! disagrees on zero: re-seat horn a"
                    + " tooth / check Axon programming. Together these will fight.");
        }
        return out;
    }

    private double moveAndRead(Servo s, int i, double position, AnalogInput encoder) {
        s.setPosition(Turret.SERVO_REVERSED[i] ? 1 - position : position);
        sleep(SETTLE_MS);
        double sum = 0;
        for (int k = 0; k < 10; k++) { sum += encoder.getVoltage(); sleep(10); }
        // Same volts -> turret angle mapping as Turret.readEncoder(), without the unwrap
        double turn = (sum / 10 - Turret.ENCODER_ZERO_VOLTS) / Turret.ENCODER_MAX_VOLTS;
        if (Turret.ENCODER_REVERSED) turn = -turn;
        return turn * 360 / Turret.ENCODER_TURNS_PER_TURRET_TURN;
    }

    private static void setPwm(Servo s, boolean enable) {
        if (!(s instanceof PwmControl)) return;
        if (enable) ((PwmControl) s).setPwmEnable(); else ((PwmControl) s).setPwmDisable();
    }

    private static double wrapDeg(double d) {
        return ((d + 180) % 360 + 360) % 360 - 180;
    }
}
