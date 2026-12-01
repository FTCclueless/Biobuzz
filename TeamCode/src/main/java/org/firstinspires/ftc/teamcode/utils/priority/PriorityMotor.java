package org.firstinspires.ftc.teamcode.utils.priority;

import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.sensors.Sensors;
import org.firstinspires.ftc.teamcode.utils.Utils;

public class PriorityMotor extends PriorityDevice {
    double lastPower = 0;
    public double power = 0;
    public DcMotorEx[] motor;
    private double[] multipier;

    Sensors sensors;

    /** Volts the powers are meant at (0 = off): power * this / battery, so a power gives the same volts on any battery. */
    public double compensateTo = 0;
    /** Set by PowerPriority: the share of the commanded power this motor may use while the battery is short. */
    public double powerScale = 1;
    private double lastScale = 1;

    private double minPowerToOvercomeStaticFriction = 0.0;
    public static final int SWITCH_FROM_STATIC_TO_KINETIC_FRICTION = 75;
    private double minPowerToOvercomeKineticFriction = 0.0;
    private long lastZeroTime = 0;

    public PriorityMotor(DcMotorEx motor, String name, double basePriority, double priorityScale, double multiplier, Sensors sensors) {
        this(new DcMotorEx[] {motor}, name, basePriority, priorityScale, new double[]{multiplier}, sensors);
    }

    public PriorityMotor(DcMotorEx motor, String name, double basePriority, double priorityScale, Sensors sensors) {
        this(new DcMotorEx[] {motor}, name, basePriority, priorityScale, new double[]{1}, sensors);
    }

    public PriorityMotor(DcMotorEx[] motor, String name, double basePriority, double priorityScale, double[] multiplier, Sensors sensors) {
        super(basePriority, priorityScale, name);
        this.motor = motor;
        this.sensors = sensors;

        minPowerToOvercomeStaticFriction = 0.0;
        minPowerToOvercomeKineticFriction = 0.0;
        lastZeroTime = System.currentTimeMillis();
        callLengthMillis = 1.6;
        this.actuatorCount = motor.length;
        this.multipier = multiplier;
    }

    public void setMinimumPowerToOvercomeStaticFriction (double value) {
        minPowerToOvercomeStaticFriction = value;
    }

    public void setMinimumPowerToOvercomeKineticFriction(double value) {
        minPowerToOvercomeKineticFriction = value;
    }

    public void setTargetPower(double power) {
        if (lastPower == 0) {
            lastZeroTime = System.currentTimeMillis();
        }
        if (compensateTo > 0) power *= compensateTo / sensors.getVoltage();
        power = Utils.minMaxClip(power, -1.0, 1.0);
        double m = (System.currentTimeMillis() > SWITCH_FROM_STATIC_TO_KINETIC_FRICTION + lastZeroTime ? minPowerToOvercomeKineticFriction : minPowerToOvercomeStaticFriction) * (13.5/sensors.getVoltage());
        power *= 1-m;
        this.power = power + m * Math.signum(power);
    }

    public void setTargetPowerSmooth(double power, double k) {
        if (lastPower == 0){
            lastZeroTime = System.currentTimeMillis();
        }
        if (power == 0) {
            this.power = 0;
            return;
        }
        power = Utils.minMaxClip(power, -1.0, 1.0);
        double m = (System.currentTimeMillis() > SWITCH_FROM_STATIC_TO_KINETIC_FRICTION + lastZeroTime ? minPowerToOvercomeKineticFriction : minPowerToOvercomeStaticFriction) * (13.5/sensors.getVoltage());
        power *= 1-m;
        power = power + m * Math.signum(power);
        this.power = power*k + this.lastPower*(1-k);
    }

    public void setPowerForced(double power) {
        if (power == 0)
            lastZeroTime = System.currentTimeMillis();

        for (int i = 0; i < motor.length; i ++) {
            AsyncWriter.setPower(motor[i], power * multipier[i]);
        }
        lastUpdateTime = System.nanoTime();
        lastPower = power;
    }

    public double getPower() {
        return power;
    }

    public double getVelocity() {
        return motor[0].getVelocity();
    }

    public double getCurrent() {
        return motor[0].getCurrent(CurrentUnit.AMPS);
    }

    @Override
    protected double commandedValue() { return power; }

    @Override
    protected boolean hasPendingWrite() { return power != lastPower || (power != 0 && powerScale != lastScale); }

    @Override
    protected double error() { return Math.abs(power * powerScale - lastPower * lastScale); }

    @Override
    protected double getPriority(double timeRemaining) {
        if (!hasPendingWrite()) {
            lastUpdateTime = System.nanoTime();
            return 0;
        }

        if (timeRemaining * 1000.0 <= costMillis()) {
            return 0;
        }

        return rank();
    }

    @Override
    protected void update() {
        for (int i = 0; i < motor.length; i ++) {
            AsyncWriter.setPower(motor[i], power * powerScale * multipier[i]);
        }
        lastScale = powerScale;
        if (power == 0){
            lastZeroTime = System.currentTimeMillis();
        }
        lastUpdateTime = System.nanoTime();
        lastPower = power;
    }
}
