package org.firstinspires.ftc.teamcode.subsystems.intake;

import android.graphics.Color;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.LogUtil;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.priority.PriorityDevice;
import org.firstinspires.ftc.teamcode.utils.priority.PriorityMotor;
import org.firstinspires.ftc.teamcode.utils.priority.nPriorityServo;

@Config
public class Intake {
    public static final String INTAKE_MOTOR = "intake";
    public static final String TRANSFER_MOTOR = "transfer";
    public static final String PIVOT_FRONT = "intakePivotFront";
    public static final String PIVOT_BACK = "intakePivotBack";

    public static final String FLOWER_SERVO = "flowerMechanism";
    public static final String LEFT_SENSOR = "leftEntranceSensor";
    public static final String RIGHT_SENSOR = "rightEntranceSensor";

    public enum Side { LEFT, RIGHT }

    public enum State {
        IDLE,
        INTAKE,
        FEED,
        EJECT,
        FLOWER
    }

    public enum BallColor { NONE, YELLOW, RED, BLUE }

    public static int CAPACITY = 4;
    public static int PRELOAD = 4;


    /** Powers below are what they do at this battery voltage; the motors scale by it / battery so a fresh and a
     *  tired battery feed the same. 0 = off (raw power). */
    public static double NOMINAL_VOLTAGE = 12.0;

    public static double EJECT_POWER = 0.7;

    public static double REJECT_POWER = 1.0;

    public static double intakePivotUpPosition = 0.35;
    public static double intakePivotDownPosition = 0.20;
    public static double flowerFrontPivotRaise = 0.03; // front pivot sits this much above down while the flower is out

    public static double backPivotUpPos = 0.539;
    public static double backPivotDownPos = 0.128;
    /** Full (4 balls): the next ball stalls the roller and its current jumps. This is the hub's current alert
     *  level at full roller power (scaled down for slower powers); over it for FULL_MS means full. The hub reports
     *  "over" in the bulk read, so checking it costs no loop time. Tune with SHOW_INTAKE_AMPS. */
    public static double FULL_CURRENT_AMPS = 5.0;
    public static long FULL_MS = 150;
    /** Ignore over-current this long after the roller starts: spin-up draws a spike too. */
    public static long FULL_IGNORE_START_MS = 400;
    /** Tuning only: reads the roller amps every loop (an extra hub command, so off in matches). */
    public static boolean SHOW_INTAKE_AMPS = false;

    public static double rollerIntakePower = 1;
    /** Roller power for teleop's intake-only LB stage. */
    public static double rollerSlowIntakePower = 0.3;
    public static double rollerFeedPower = 1;
    /** Transfer while intaking (LB stage 1). It stalls against the closed blocker, and a stalled motor's
     *  current scales with power: at 1.0 this sagged the battery to ~9 V and starved the flywheel. */
    public static double transferIntakePower = 0.6;
    public static double transferFeedPower = 0.6;
    /** Right before a shot feeds, the transfer runs backward this long at this power, then forward. */
    public static long TRANSFER_BACKOFF_MS = 100;
    public static double TRANSFER_BACKOFF_POWER = -0.3;
    private long transferFeedStartedAt = -1; // -1: the transfer isn't feeding forward
    /** Transfer power while the driver holds the nudge button: low enough not to jam balls into the closed blocker. */
    public static double transferNudgePower = 0.4;
    // Provisional normalized positions. Tune on the assembled mechanism.
    public static double flowerMechUpPosition = 0.55;
    public static double flowerMechDownPosition = 0.88;
    public static long FLOWER_UP_WAIT_MS = 300;
    /** The real flower swings slower than its servo model: autos wait at least this long after it's commanded. */
    public static long FLOWER_SWING_MS = 750;
    /** How long the back intake takes to really get up after it's told to: the flower waits this long before swinging. */
    public static long BACK_UP_MS = 600;

    public static double PRESENT_CM = 4.0;
    public static boolean BEAM_ACTIVE_LOW = true;
    public static long MIN_PRESENT_MS = 30;
    public static long MIN_GAP_MS = 40;
    public static long REJECT_MIN_MS = 250;
    public static long REJECT_MAX_MS = 800;

    public static boolean USE_COLOR = true;
    public static double YELLOW_HUE_MIN = 35, YELLOW_HUE_MAX = 75;
    public static double BLUE_HUE_MIN = 190, BLUE_HUE_MAX = 250;
    public static double RED_HUE_BELOW = 20, RED_HUE_ABOVE = 335;
    public static double MIN_SATURATION = 0.35;

    private static int carriedCount = -1;

    private final Robot robot;
    public final PriorityMotor intakeMotor, transferMotor;
    private final nPriorityServo flowerMechanismServo;
    public final nPriorityServo frontPivot, backPivot;
    private final EntranceSensor[] sensors = new EntranceSensor[2];
    //private final BallCounter counter;

    public State state = State.IDLE;
    public boolean overridePivotSide = true;
    public boolean pivotSideFront = true;
    public boolean pivotsUp = false;
    public boolean manualPivots = false;
    public boolean backDisabled = false;
    public boolean rollerOff = false;
    private boolean reversed = false;
    /** The intake tester turns this off, to read the stall current with 4 balls in. */
    public boolean stopWhenFull = true;
    private final FullDetector fullDetector = new FullDetector();
    private double alertAmps = Double.NaN; // last current alert written to the hub
    /** Teleop sets this each loop while the nudge button is held; only acts when the transfer would otherwise be off. */
    public boolean nudgeTransfer = false;
    /** INTAKE also runs the transfer forward (teleop's first LB stage). Off = rollers only. */
    public boolean transferOnIntake = false;
    /** INTAKE runs the rollers at rollerSlowIntakePower instead of rollerIntakePower. */
    public boolean slowIntake = false;
    private Double rollerFeedPowerOverride;
    private Double transferFeedPowerOverride;
    private int lastDirection = 0;
    /** The entrance sensors are I2C reads every loop and nothing in a match uses them while ball counting is
     *  off, so only the sensor testers turn this on. */
    public boolean readEntranceSensors = false;

    private long rejectStart = -1;
    private String rejectReason = "";
    private Side rejectSide = null;

    private boolean flowerWanted;
    private boolean flowerCommandedDown;
    private long flowerUpAt = 0;
    private long flowerSwungAt = 0; // ms the flower was last commanded up or down
    private long backUpAt = 0; // ms the back intake was last told to go up
    private double flowerLift = 0;
    private boolean flowerSettled = false;
    private State afterFlower = State.IDLE;
    private boolean frontDown;

    public Intake(Robot robot) {
        this.robot = robot;

        intakeMotor = new PriorityMotor(
                new DcMotorEx[]{robot.hardwareMap.get(DcMotorEx.class, INTAKE_MOTOR)},
                "intake", 2, 4, new double[]{-1}, robot.sensors);

        transferMotor = new PriorityMotor(
                new DcMotorEx[]{robot.hardwareMap.get(DcMotorEx.class, TRANSFER_MOTOR)},
                "transfer", 2, 4, new double[]{-1}, robot.sensors);

        flowerMechanismServo = new nPriorityServo(
                new Servo[]{robot.hardwareMap.get(Servo.class, FLOWER_SERVO)},
                FLOWER_SERVO, nPriorityServo.ServoType.AXON_MINI_EXTENDED,
                0, 1, flowerMechUpPosition, new boolean[]{false}, 6, 7);

        frontPivot = new nPriorityServo(new Servo[]{robot.hardwareMap.get(Servo.class, PIVOT_FRONT)},
                "intakePivotFront", nPriorityServo.ServoType.AXON_MINI, 0,
                1, intakePivotUpPosition, new boolean[]{false}, 6, 7);
        backPivot = new nPriorityServo(new Servo[]{robot.hardwareMap.get(Servo.class, PIVOT_BACK)},
                "intakePivotBack", nPriorityServo.ServoType.AXON_MINI, 0,
                1, backPivotUpPos, new boolean[]{false}, 6, 7);

        robot.hardwareQueue.addDevices(intakeMotor, flowerMechanismServo, backPivot, frontPivot, transferMotor);
        // In auto each of these gets one write per move. If the hub missed it, it was never sent again (the target
        // doesn't change), so the back intake could stay down under the flower. Resend; over 500 ms like the flywheel.
        for (PriorityDevice d : new PriorityDevice[]{flowerMechanismServo, frontPivot, backPivot}) {
            d.setCritical(true).setMaxStaleness(0.55);
        }
        // Same for the transfer's stop: a lost 0 kept it feeding into the gate, so a shot fired as the gate opened.
        transferMotor.setCritical(true).setMaxStaleness(0.25);

        sensors[Side.LEFT.ordinal()] = new EntranceSensor(robot, LEFT_SENSOR);
        sensors[Side.RIGHT.ordinal()] = new EntranceSensor(robot, RIGHT_SENSOR);

        int start = Globals.RUNMODE == RunMode.TELEOP ? Math.max(carriedCount, 0) : PRELOAD;
        //counter = new BallCounter(2, start, CAPACITY + 3, MIN_PRESENT_MS, MIN_GAP_MS);
    }

    public void update() {
        long now = System.currentTimeMillis();
        intakeMotor.compensateTo = transferMotor.compensateTo = NOMINAL_VOLTAGE;

        //counter.shot(robot.shooter.flywheel.consumeShots());
        for (Side s : Side.values()) {
            EntranceSensor es = sensors[s.ordinal()];
            if (readEntranceSensors) es.read();
            //counter.update(s.ordinal(), es.present, lastDirection, now);
        }
        checkRejects(now, state == State.INTAKE);
        if (state != State.INTAKE || reversed || slowIntake) fullDetector.reset(); // the next forward intake starts a new check

        int direction = 0;
        if (state != State.FEED) transferFeedStartedAt = -1;
        switch (state) {
            case IDLE:
                intakeMotor.setTargetPower(0);
                transferMotor.setTargetPower(0);
                pivotDown(false);
                break;
            case INTAKE:
                direction = runIntake(now);
                break;
            case FEED:
                intakeMotor.setTargetPower(rollerFeedPowerOverride == null ? rollerFeedPower : rollerFeedPowerOverride);
                double feedTransfer = transferFeedPowerOverride == null ? transferFeedPower : transferFeedPowerOverride;
                // Both shot paths (manualShoot and the SHOOT state) feed through here: back off when the transfer starts.
                if (feedTransfer <= 0) transferFeedStartedAt = -1;
                else if (transferFeedStartedAt < 0) transferFeedStartedAt = now;
                transferMotor.setTargetPower(feedTransfer > 0 && now - transferFeedStartedAt < TRANSFER_BACKOFF_MS
                        ? TRANSFER_BACKOFF_POWER : feedTransfer);
                pivotDown(true);
                break;
            case EJECT:
                intakeMotor.setTargetPower(-EJECT_POWER);
                transferMotor.setTargetPower(-EJECT_POWER);

                pivotDown(true);
                direction = -1;
                break;
            case FLOWER:
                intakeMotor.setTargetPower(flowerWanted ? rollerIntakePower : 0);
                transferMotor.setTargetPower(flowerWanted && transferOnIntake ? transferIntakePower : 0);
                setBackPivot(backPivotUpPos);
                if (flowerCommandedDown != flowerWanted || (!flowerSettled && !flowerMechanismServo.inPosition())) {
                    flowerUpAt = 0;
                    flowerSettled = false;
                    frontPivot.setTargetPos(intakePivotDownPosition + flowerFrontPivotRaise);
                    // The flower can't get past the back intake until it's really up, and the real servo is slower than its model.
                    if (frontPivot.inPosition() && backPivot.inPosition() && now - backUpAt >= BACK_UP_MS) {
                        flowerMechanismServo.setTargetPos(flowerWanted ? flowerMechDownPosition : flowerMechUpPosition);
                        if (flowerCommandedDown != flowerWanted) flowerSwungAt = now;
                        flowerCommandedDown = flowerWanted;
                    }
                } else if (!flowerWanted && flowerUpAt == 0) {
                    flowerUpAt = now;
                } else if (flowerWanted || (now - flowerUpAt >= FLOWER_UP_WAIT_MS
                        && now - flowerSwungAt >= FLOWER_SWING_MS)) { // the real flower must be up before the pivots move under it
                    if (flowerWanted) {
                        flowerSettled = true;
                        flowerMechanismServo.setTargetPos(flowerMechDownPosition - flowerLift);
                    }
                    // The front intake is on the flower's side: a little above down under a lowered flower, back down once it's raised.
                    frontPivot.setTargetPos(intakePivotDownPosition + (flowerWanted ? flowerFrontPivotRaise : 0));
                    if (!flowerWanted && frontPivot.inPosition()) {
                        state = afterFlower;
                        afterFlower = State.IDLE;
                    }
                }
                break;
        }

        if (nudgeTransfer && (state == State.IDLE || (state == State.INTAKE && !reversed && !rejecting()))) {
            transferMotor.setTargetPower(transferNudgePower);
        }

        if (rollerOff) intakeMotor.setTargetPower(0);

        lastDirection = direction;
        //carriedCount = counter.count();
        updateTelemetry();
    }

    private int runIntake(long now) {
        if (rejecting()) {
            intakeMotor.setTargetPower(-REJECT_POWER);
            transferMotor.setTargetPower(-REJECT_POWER);

            pivotDown(true);
            return -1;
        }
        double rollerPower = slowIntake ? rollerSlowIntakePower : rollerIntakePower;
        // Stall current scales with power. Only write the alert when it changes: each write is a hub command.
        double alert = FULL_CURRENT_AMPS * Math.abs(rollerPower);
        if (alert != alertAmps) {
            intakeMotor.motor[0].setCurrentAlert(alert, CurrentUnit.AMPS);
            alertAmps = alert;
        }
        // Full: both sides up and the roller off, or it keeps stalling on the 4th ball. Reverse still works.
        if (!reversed && !slowIntake && fullDetector.update(intakeMotor.motor[0]::isOverCurrent, now) && stopWhenFull) {
            intakeMotor.setTargetPower(0);
            transferMotor.setTargetPower(0);
            pivotDown(false);
            return 0;
        }
        pivotDown(true);
        intakeMotor.setTargetPower(rollerPower * (reversed ? -1 : 1));
        transferMotor.setTargetPower(reversed ? -transferIntakePower : transferOnIntake ? transferIntakePower : 0);

        return reversed ? -1 : 1;
    }

    public String sidesDown() {
        boolean front = Math.abs(frontPivot.getTargetPos() - intakePivotUpPosition) > 0.01;
        boolean back = Math.abs(backPivot.getTargetPos() - backPivotUpPos) > 0.01;
        return front && back ? "both" : front ? "front" : back ? "back" : "none";
    }

    public String sideMode() {
        return pivotSide() ? "front" : "back";
    }

    private boolean pivotSide()
    {
        return overridePivotSide && pivotSideFront;
    }

    public void pivotDown(boolean down)
    {
        if (manualPivots) down = true;
        frontDown = down && (!pivotsUp || reversed || state == State.EJECT);
        frontPivot.setTargetPos(frontDown ? intakePivotDownPosition : intakePivotUpPosition);
        setBackPivot(frontDown && !backDisabled ? backPivotDownPos : backPivotUpPos);
    }

    private void setBackPivot(double pos) {
        boolean wasUp = Math.abs(backPivot.getTargetPos() - backPivotUpPos) < 1e-4;
        if (!wasUp && Math.abs(pos - backPivotUpPos) < 1e-4) backUpAt = System.currentTimeMillis();
        backPivot.setTargetPos(pos);
    }

    private void checkRejects(long now, boolean intaking) {
        return;
        /*if (!intaking) {
            rejectStart = -1;
            return;

        }
        if (rejecting()) {
            long t = now - rejectStart;
            boolean clear = rejectSide != null ? !sensors[rejectSide.ordinal()].present
                    : !sensors[0].present && !sensors[1].present;
            boolean done = t >= REJECT_MIN_MS && clear
                    && (!"over limit".equals(rejectReason) || counter.count() <= CAPACITY);
            if (done || t >= REJECT_MAX_MS) rejectStart = -1;
            return;
        }
        for (Side s : Side.values()) {
            EntranceSensor es = sensors[s.ordinal()];
            if (counter.count() > CAPACITY && es.present) {
                startReject(now, "over limit", s);
                return;
            }
            if (isOpponentNectar(es.ball)) {
                startReject(now, "opponent nectar", s);
                return;
            }
        }
        if (counter.count() > CAPACITY) startReject(now, "over limit", null);*/
    }

    private void startReject(long now, String reason, Side s) {
        rejectStart = now;
        rejectReason = reason;
        rejectSide = s;
    }

    private boolean rejecting() { return rejectStart >= 0; }

    private static boolean isOpponentNectar(BallColor c) {
        return (Globals.isRed && c == BallColor.BLUE) || (!Globals.isRed && c == BallColor.RED);
    }

    public void intake() { go(State.INTAKE); }

    public void feed() {
        rollerFeedPowerOverride = null;
        transferFeedPowerOverride = null;
        go(State.FEED);
    }

    public void feed(double rollerPower, double transferPower) {
        rollerFeedPowerOverride = rollerPower;
        transferFeedPowerOverride = transferPower;
        go(State.FEED);
    }

    public void eject() { go(State.EJECT); }

    public void stop() { go(State.IDLE); }

    private void go(State next) {
        if (flowerOut()) {
            flowerWanted = false;
            afterFlower = next;
            state = State.FLOWER;
        } else {
            state = next;
        }
    }

    private boolean flowerOut() {
        return flowerCommandedDown || (state == State.FLOWER && !flowerMechanismServo.inPosition());
    }

    public void setFlowerLift(double lift) {
        flowerLift = lift;
    }

    public void enterFlower() {
        flowerLift = 0;
        flowerWanted = true;
        afterFlower = State.IDLE;
        state = State.FLOWER;
    }

    public void leaveFlower() {
        if (state != State.FLOWER && !flowerOut()) return;
        flowerLift = 0;
        flowerWanted = false;
        afterFlower = State.IDLE;
        state = State.FLOWER;
    }

    public void toggleFlower() {
        if (isFlowerDown()) leaveFlower(); else enterFlower();
    }

    public boolean isFlowerDown() { return state == State.FLOWER && flowerWanted; }

    public boolean flowerBusy() {
        return state == State.FLOWER && (flowerCommandedDown != flowerWanted
                || System.currentTimeMillis() - flowerSwungAt < FLOWER_SWING_MS
                || !flowerMechanismServo.inPosition() || !frontPivot.inPosition()
                || (!flowerWanted && Math.abs(frontPivot.getTargetPos() - intakePivotDownPosition) > 1e-4));
    }

    /*public int getBallCount() { return counter.count(); }

    public void setBallCount(int n) { counter.set(n); carriedCount = counter.count(); }

    public boolean isFull() { return counter.count() >= CAPACITY; }*/

    public boolean hasSensor(Side s) { return sensors[s.ordinal()].kind != EntranceSensor.Kind.MISSING; }

    public boolean isBallPresent(Side s) { return sensors[s.ordinal()].present; }

    public BallColor getBallColor(Side s) { return sensors[s.ordinal()].ball; }

    public double getSensorDistanceCm(Side s) { return sensors[s.ordinal()].distanceCm; }

    public String getSensorKind(Side s) { return sensors[s.ordinal()].kind.toString(); }

    public boolean hasColorSensor(Side s) { return sensors[s.ordinal()].colorSensor != null; }

    public void reqIntake(boolean req) { if (req) intake(); }

    public void reqShoot(boolean req) { if (req) feed(); }

    public void reqOff(boolean req) { if (req) stop(); }

    public void setRollerDirection(boolean reversed) { this.reversed = reversed; }

    private void updateTelemetry() {
        TelemetryUtil.packet.put("Intake : state", state);
        TelemetryUtil.packet.put("Intake : sides down", sidesDown());
        TelemetryUtil.packet.put("Intake : side mode", sideMode());
        //TelemetryUtil.packet.put("Intake : balls", counter.count());
        //TelemetryUtil.packet.put("Intake : full", isFull());
        TelemetryUtil.packet.put("Intake : rejecting", rejecting() ? rejectReason : "no");
        TelemetryUtil.packet.put("Intake : full", fullDetector.full);
        TelemetryUtil.packet.put("Intake : over current", fullDetector.lastOver);
        if (SHOW_INTAKE_AMPS) TelemetryUtil.packet.put("Intake : amps", intakeMotor.getCurrent());
        TelemetryUtil.packet.put("Intake : reversed", reversed);
        TelemetryUtil.packet.put("Intake : flower target", flowerMechanismServo.getTargetPos());
        TelemetryUtil.packet.put("Intake : back pivot target", backPivot.getTargetPos());
        TelemetryUtil.packet.put("Intake : flower busy", flowerBusy());
        LogUtil.intakeState.set(state.toString());
        LogUtil.intakeReversed.set(reversed);
    }

    /** Latches full when the roller stays over its current alert. Pure (time and flag passed in) so it unit-tests. */
    static final class FullDetector {
        boolean full = false;
        boolean lastOver = false;
        private long startMs = -1, overSince = -1;

        /** Roller stopped or reversed: the next update starts a new check. */
        void reset() { startMs = -1; overSince = -1; }

        boolean update(java.util.function.BooleanSupplier overCurrent, long now) {
            if (startMs < 0) { startMs = now; full = false; }
            if (full) return true;
            lastOver = overCurrent.getAsBoolean();
            if (now - startMs < FULL_IGNORE_START_MS || !lastOver) { overSince = -1; return false; }
            if (overSince < 0) overSince = now;
            return full = now - overSince >= FULL_MS;
        }
    }

    private static final class EntranceSensor {
        enum Kind { DISTANCE, BEAM, MISSING }

        final Kind kind;
        private final DistanceSensor distance;
        private final NormalizedColorSensor colorSensor;
        private final DigitalChannel beam;

        boolean present = false;
        BallColor ball = BallColor.NONE;
        double distanceCm = Double.NaN;

        EntranceSensor(Robot robot, String name) {
            DistanceSensor d = robot.hardwareMap.tryGet(DistanceSensor.class, name);
            DigitalChannel b = d == null ? robot.hardwareMap.tryGet(DigitalChannel.class, name) : null;
            distance = d;
            beam = b;
            colorSensor = d instanceof NormalizedColorSensor ? (NormalizedColorSensor) d : null;
            if (b != null) b.setMode(DigitalChannel.Mode.INPUT);
            kind = d != null ? Kind.DISTANCE : b != null ? Kind.BEAM : Kind.MISSING;
        }

        void read() {
            switch (kind) {
                case DISTANCE:
                    distanceCm = distance.getDistance(DistanceUnit.CM);
                    present = distanceCm < PRESENT_CM;
                    break;
                case BEAM:
                    present = beam.getState() != BEAM_ACTIVE_LOW;
                    break;
                default:
                    present = false;
            }
            ball = present && USE_COLOR && colorSensor != null ? classify() : BallColor.NONE;
        }

        private BallColor classify() {
            NormalizedRGBA c = colorSensor.getNormalizedColors();
            float[] hsv = new float[3];
            Color.RGBToHSV((int) (Math.min(1, c.red) * 255), (int) (Math.min(1, c.green) * 255),
                    (int) (Math.min(1, c.blue) * 255), hsv);
            double hue = hsv[0], sat = hsv[1];
            if (sat < MIN_SATURATION) return BallColor.NONE;
            if (hue >= YELLOW_HUE_MIN && hue <= YELLOW_HUE_MAX) return BallColor.YELLOW;
            if (hue >= BLUE_HUE_MIN && hue <= BLUE_HUE_MAX) return BallColor.BLUE;
            if (hue <= RED_HUE_BELOW || hue >= RED_HUE_ABOVE) return BallColor.RED;
            return BallColor.NONE;
        }
    }
}
