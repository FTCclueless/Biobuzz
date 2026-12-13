package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.control.LQRController;
import org.firstinspires.ftc.teamcode.control.MechanismModel;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.LogUtil;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.priority.PriorityMotor;

@Config
public class Flywheel {
    public static final String MOTOR_1 = "shooter1";
    public static final String MOTOR_2 = "shooter2";
    // Motor whose encoder input the flywheel encoder cable is plugged into. "" = shooter1's own port.
    // The drive motors' encoder inputs are free because Pedro localizes with the Pinpoint.
    // Read once at init, so restart the OpMode after changing it.
    public static String ENCODER_PORT = "leftFront";

    public static double TICKS_PER_MOTOR_REV = 28.0;

    public static double WHEEL_REVS_PER_MOTOR_REV = 20.0 / 30.0;

    public static double WHEEL_DIAMETER = 3.0;

    public static boolean MOTOR_REVERSED = false;

    public static boolean MOTOR_2_OPPOSED = false;

    public static double SHOT_DIP = 25.0;

    public static long SHOT_LOCKOUT_MS = 150;

    public static double kV = 0.019072;

    public static double kA = 0.003728;

    public static double kS = 1.7866;

    // LQR stiffness. Below ~30 the gain stops rising (one-step deadbeat limit) and loop delay makes
    // it overshoot; near top speed there are only ~1.5 V of headroom anyway, so softer costs little.
    public static double MAX_VELOCITY_ERROR = 30.0;

    public static double MAX_EFFORT = 8.0;

    // Integral trim, V per (in/s * s). The LQR gain alone is P-only and tops out near
    // kV*e^(-dt/tau)/(1-e^(-dt/tau)) (~0.09 V per in/s here), so a 1 V feedforward error
    // leaves a ~10 in/s offset whatever MAX_VELOCITY_ERROR is. This removes it.
    public static double kI = 0.030;
    /** Only integrate within this error (in/s), so spin-up and shot dips don't wind it up. */
    public static double I_BAND = 60.0;
    /** Most the integral may add or remove (V). 3 left ~40 in/s when the feedforward was ~35% high. */
    public static double I_MAX = 5.0;
    /** Reads each motor's power and current back from the hub every 10th loop: 4 extra bus reads, keep off for matches. */
    public static boolean DEBUG_MOTORS = false;

    /** Loop time the LQR gain is built for until the measured loop time is known; after that the gain
     *  is rebuilt whenever the smoothed loop time drifts more than 10% from what it was built at. */
    public static double CONTROL_DT = 0.02;
    /** The volts the controller may ever ask for (and the most the current cap allows). */
    static final double MAX_VOLTS = 12.0;
    // Command-to-measurement delay (s) the LQR predicts across: the hub's velocity reading and
    // the motor write each lag about a loop. Without it the near-deadbeat gain oscillates.
    public static double LATENCY = 0.00;

    public static final FlywheelFeedforward FF_TABLE = new FlywheelFeedforward();

    static {
        FF_TABLE.put(154.6, 4.699);
        FF_TABLE.put(250, 6.650);
        FF_TABLE.put(353.1, 8.488);
        FF_TABLE.put(450, 10.276);
        FF_TABLE.put(529.9, 11.959);
    }

    public static boolean USE_FF_TABLE = true;

    public static double MAX_SPIN_UP_ACCEL = 900.0;

    // Per-motor current limit, always on: amps ABOVE what holding the current speed takes (~1 A),
    // i.e. the accelerating current. Measured from the hold volts, not back-EMF, so a table with a
    // big friction offset can never cap the wheel below its target. Spin-up is still ~0.33 s to
    // 500 in/s at 4 A. Lower it if the hubs brown out, raise it for faster recovery.
    public static double MAX_MOTOR_AMPS = 4.0;
    public static double MOTOR_RESISTANCE = 1.3; // ohms: 12 V / 9.2 A stall, bare goBILDA 6000 rpm

    public static double SPIN_UP_THRESH = 150.0;

    public static double VELOCITY_FILTER_THRESH = 60.0;
    public static double VELOCITY_FILTER_LOW = 0.05;
    public static double VELOCITY_FILTER_HIGH = 0.5;
    /** The two filter gains above are per loop of this length; other loop times get the same time constant. */
    public static double VELOCITY_FILTER_REF_DT = 0.02;

    public static double AT_VEL_THRESH = 20.0;

    private final Robot robot;
    public final PriorityMotor flywheel;
    private final DcMotorEx motorRaw, motor2, encoder;
    private int debugLoop = 0;

    private LQRController controller;
    private double builtWith_kV, builtWith_kA, builtWith_kS, builtWith_dt, builtWith_latency;
    private double builtWith_maxError, builtWith_maxEffort;
    private double loopEst = 0, builtDt;

    private double targetVelocity = 0.0;
    private double baseTarget = 0.0;
    public static double velOffset = 0;
    private double rampedTarget = 0.0;
    private double filteredVelocity = 0.0;
    private double lastReference = 0.0;
    private double integral = 0.0;
    private int pendingShots = 0;
    private int totalShots = 0;
    private long lastShotTime = 0;
    private boolean wasAtSpeed = false;

    public Flywheel(Robot robot) {
        this.robot = robot;

        motorRaw = robot.hardwareMap.get(DcMotorEx.class, MOTOR_1);
        motor2 = robot.hardwareMap.get(DcMotorEx.class, MOTOR_2);
        for (DcMotorEx m : new DcMotorEx[]{motorRaw, motor2}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        encoder = ENCODER_PORT.isEmpty() ? motorRaw : robot.hardwareMap.get(DcMotorEx.class, ENCODER_PORT);
        double dir = MOTOR_REVERSED ? -1 : 1;

        flywheel = new PriorityMotor(new DcMotorEx[]{motorRaw, motor2}, "flywheel", 3, 5,
                new double[]{dir, MOTOR_2_OPPOSED ? -dir : dir}, robot.sensors);

        // At full output the power stops changing, so a write the hub missed was never sent again and the wheel
        // sat short of its target. Must be over 500 ms: the SDK drops a repeat of the same power before that.
        flywheel.setMaxStaleness(0.55);
        robot.hardwareQueue.addDevice(flywheel);
        rebuildController();
    }

    private void rebuildController() {
        builtDt = loopEst > 0 ? loopEst : CONTROL_DT;
        controller = new LQRController(MechanismModel.flywheel(kV, kA, kS), builtDt)
                .tolerances(new double[]{MAX_VELOCITY_ERROR}, MAX_EFFORT)

                .outputLimits(0.0, MAX_VOLTS)
                .latencyCompensation(LATENCY)
                .voltageCompensation(true);
        builtWith_kV = kV;
        builtWith_kA = kA;
        builtWith_kS = kS;
        builtWith_dt = CONTROL_DT;
        builtWith_latency = LATENCY;
        builtWith_maxError = MAX_VELOCITY_ERROR;
        builtWith_maxEffort = MAX_EFFORT;
    }

    private boolean constantsChanged() {
        return kV != builtWith_kV || kA != builtWith_kA || kS != builtWith_kS
                || CONTROL_DT != builtWith_dt
                || LATENCY != builtWith_latency
                || MAX_VELOCITY_ERROR != builtWith_maxError
                || MAX_EFFORT != builtWith_maxEffort
                || (loopEst > 0 && Math.abs(loopEst - builtDt) > 0.1 * builtDt);
    }

    public void update() {
        targetVelocity = withOffset();
        // The first loop's loopTime spans since boot; a pause can be long too. Neither is a real step.
        boolean realStep = robot.sensors.loopTime > 0 && robot.sensors.loopTime < 0.1;
        double dt = realStep ? robot.sensors.loopTime : CONTROL_DT;
        if (realStep) loopEst = loopEst == 0 ? dt : loopEst + 0.05 * (dt - loopEst);
        if (constantsChanged()) rebuildController();

        double actualVelocity = getRawVelocity();
        filteredVelocity += filterAlpha(actualVelocity - filteredVelocity, dt) * (actualVelocity - filteredVelocity);
        if (filteredVelocity < SPIN_UP_THRESH && targetVelocity > rampedTarget) {
            rampedTarget = Math.min(targetVelocity, rampedTarget + MAX_SPIN_UP_ACCEL * dt);
        } else {
            rampedTarget = targetVelocity;
        }

        double power;
        if (targetVelocity <= 1.0) {
            rampedTarget = 0;
            lastReference = 0;
            integral = 0;
            controller.reset(0, filteredVelocity);
            power = 0;
        } else {
            controller.setVelocityGoal(rampedTarget);
            // Inside the controller, so the latency predictor and anti-windup see the capped volts.
            controller.outputLimits(0.0, maxVolts(actualVelocity));
            power = controller.calculateVelocity(filteredVelocity, robot.sensors.getVoltage(),
                    feedforwardVolts(rampedTarget, dt) + integral);
            integral = integrate(integral, rampedTarget - filteredVelocity, dt, controller.isSaturated());
        }
        power = Math.max(0.0, Math.min(1.0, power));
        flywheel.setTargetPower(power);
        detectShot(actualVelocity);

        TelemetryUtil.packet.put("Flywheel : Power Applied", power * 100);
        TelemetryUtil.packet.put("Flywheel : Est Amps Per Motor",
                motorAmps(power * robot.sensors.getVoltage(), actualVelocity));
        TelemetryUtil.packet.put("Flywheel : Target Velocity", targetVelocity);
        TelemetryUtil.packet.put("Flywheel : Ramped Target", rampedTarget);
        TelemetryUtil.packet.put("Flywheel : Filtered Velocity", filteredVelocity);
        TelemetryUtil.packet.put("Flywheel : Raw Velocity", actualVelocity);
        TelemetryUtil.packet.put("Flywheel : Encoder Ticks", getRawPosition());
        TelemetryUtil.packet.put("Flywheel : Shots", totalShots);
        TelemetryUtil.packet.put("Flywheel : Error", rampedTarget - filteredVelocity);
        TelemetryUtil.packet.put("Flywheel : Feedforward (V)", controller.lastFeedforward());
        TelemetryUtil.packet.put("Flywheel : Feedback (V)", controller.lastFeedback());
        TelemetryUtil.packet.put("Flywheel : Integral (V)", integral);
        TelemetryUtil.packet.put("Flywheel : Saturated", controller.isSaturated() ? 1 : 0);
        TelemetryUtil.packet.put("Flywheel : Battery limited", batteryLimited() ? 1 : 0);
        TelemetryUtil.packet.put("Flywheel : Gain built for loop (ms)", builtDt * 1000);
        TelemetryUtil.packet.put("Flywheel : FF source", usingTable() ? 1 : 0);
        // Held steady, these two should match. Applied well below table = speed reads high or the
        // feedforward table is stale for this robot; re-run the characterizer.
        TelemetryUtil.packet.put("Flywheel : Applied V", power * robot.sensors.getVoltage());
        TelemetryUtil.packet.put("Flywheel : Table V at actual speed", steadyVolts(filteredVelocity));
        if (DEBUG_MOTORS && ++debugLoop % 10 == 0) {
            // Both motors share one shaft: equal-magnitude power and similar current = both pulling.
            TelemetryUtil.packet.put("Flywheel : M1 power (hub)", motorRaw.getPower());
            TelemetryUtil.packet.put("Flywheel : M2 power (hub)", motor2.getPower());
            TelemetryUtil.packet.put("Flywheel : M1 amps", motorRaw.getCurrent(CurrentUnit.AMPS));
            TelemetryUtil.packet.put("Flywheel : M2 amps", motor2.getCurrent(CurrentUnit.AMPS));
        }
        LogUtil.flywheelTarget.set(targetVelocity);
        LogUtil.flywheelVelocity.set(actualVelocity);
    }

    /** Share of a new reading the filter takes: the per-VELOCITY_FILTER_REF_DT gain, compounded over dt. */
    static double filterAlpha(double error, double dt) {
        double alpha = Math.abs(error) <= VELOCITY_FILTER_THRESH ? VELOCITY_FILTER_LOW : VELOCITY_FILTER_HIGH;
        return 1 - Math.pow(1 - alpha, dt / VELOCITY_FILTER_REF_DT);
    }

    /** The battery, not the 12 V or current cap, is what holds the wheel back: other motors giving way would help.
     *  A target past what MAX_VOLTS holds doesn't count; no battery reaches it, so shedding would never end. */
    public boolean batteryLimited() {
        double vBat = robot.sensors.getVoltage();
        return targetVelocity > 1.0 && controller.isSaturated() && controller.lastOutputVolts() >= vBat - 1e-6
                && steadyVolts(targetVelocity) <= MAX_VOLTS;
    }

    private double feedforwardVolts(double reference, double dt) {
        double refAccel = dt > 0 ? (reference - lastReference) / dt : 0;
        lastReference = reference;

        refAccel = Math.max(-MAX_SPIN_UP_ACCEL, Math.min(MAX_SPIN_UP_ACCEL, refAccel));

        return steadyVolts(reference) + kA * refAccel;
    }

    /** Volts that hold this speed: equal to the motors' back-EMF plus friction there. */
    private static double steadyVolts(double velocity) {
        return usingTable() ? FF_TABLE.volts(velocity) : kS + kV * velocity;
    }

    /** Back-EMF at this speed: the volts that hold it, minus the friction part (the volts that hold 0). */
    private static double backEmf(double velocity) { return steadyVolts(velocity) - steadyVolts(0); }

    /** Most volts that keep each motor within MAX_MOTOR_AMPS of its holding current at this speed. */
    static double maxVolts(double velocity) {
        return Math.min(MAX_VOLTS, steadyVolts(velocity) + MAX_MOTOR_AMPS * MOTOR_RESISTANCE);
    }

    static double motorAmps(double volts, double velocity) {
        return (volts - backEmf(velocity)) / MOTOR_RESISTANCE;
    }

    static double integrate(double integral, double error, double dt, boolean saturated) {
        // Anti-windup: hold while the output is clipped, or while far BELOW target (spin-up, shot
        // dips). Far above target is not exempt: with the output unclipped, that only happens when
        // the feedforward is too high, and a frozen integral there left a steady ~100 in/s overshoot.
        if (saturated || error >= I_BAND) return integral;
        return Math.max(-I_MAX, Math.min(I_MAX, integral + kI * error * dt));
    }

    public static boolean usingTable() { return USE_FF_TABLE && !FF_TABLE.isEmpty(); }

    private void detectShot(double rawVelocity) {
        long now = System.currentTimeMillis();
        if (targetVelocity <= 1.0) {
            wasAtSpeed = false;
            return;
        }
        if (wasAtSpeed && targetVelocity - rawVelocity > SHOT_DIP
                && now - lastShotTime > SHOT_LOCKOUT_MS) {
            pendingShots++;
            totalShots++;
            lastShotTime = now;
            wasAtSpeed = false;
        } else if (Math.abs(targetVelocity - filteredVelocity) <= AT_VEL_THRESH) {
            wasAtSpeed = true;
        }
    }

    public int consumeShots() {
        int n = pendingShots;
        pendingShots = 0;
        return n;
    }

    public int getTotalShots() { return totalShots; }

    public void setTargetVelocity(double targetVelocity) {
        baseTarget = targetVelocity;
        this.targetVelocity = withOffset();
    }

    private double withOffset() {
        boolean trim = Globals.RUNMODE == RunMode.TELEOP && baseTarget > 1.0;
        return trim ? Math.max(0, baseTarget + velOffset) : baseTarget;
    }

    public double getFilteredVelocity() { return filteredVelocity; }

    public double getRawVelocity() {
        double motorRevsPerSec = encoder.getVelocity() / TICKS_PER_MOTOR_REV;
        return Math.abs(motorRevsPerSec * WHEEL_REVS_PER_MOTOR_REV * Math.PI * WHEEL_DIAMETER);
    }

    /** Encoder ticks, for checking the encoder counts at all. */
    public double getRawPosition() { return encoder.getCurrentPosition(); }

    public double getTargetVelocity() { return targetVelocity; }

    public double gain() { return controller.velocityGain(); }

    /** True when last loop's output was clipped (full battery or the current cap). */
    public boolean isSaturated() { return controller.isSaturated(); }

    public boolean atVel() { return atVel(AT_VEL_THRESH); }

    public boolean atVel(double thresh) {
        return Math.abs(targetVelocity - filteredVelocity) <= thresh;
    }
}