package org.firstinspires.ftc.teamcode.utils.priority;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;

import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.List;

public class PowerPriorityTest {
    /** A hardware interface that records the value of every setPower / setPosition and ignores the rest. */
    @SuppressWarnings("unchecked")
    static <T> T fake(Class<T> type, List<Double> writes) {
        return (T) Proxy.newProxyInstance(type.getClassLoader(), new Class<?>[]{type}, (p, m, args) -> {
            if ((m.getName().equals("setPower") || m.getName().equals("setPosition")) && args != null) writes.add((Double) args[0]);
            Class<?> r = m.getReturnType();
            if (m.getName().equals("hashCode")) return System.identityHashCode(p);
            if (m.getName().equals("equals")) return p == args[0];
            return r == boolean.class ? (Object) false : r == double.class ? (Object) 0.0 : r == int.class ? (Object) 0 : null;
        });
    }

    static PriorityMotor motor(List<Double> writes) {
        return new PriorityMotor(fake(DcMotorEx.class, writes), "m", 1, 1, null);
    }

    @Test
    public void lowestPriorityGivesWayFirstAndComesBackSlower() {
        PriorityMotor intake = motor(new ArrayList<>()), transfer = motor(new ArrayList<>());
        PowerPriority pp = new PowerPriority();
        for (int i = 0; i < 10; i++) pp.update(true, 0.02, intake, transfer); // 0.2 s starved at 5/s = 1 motor
        assertEquals(PowerPriority.MIN_SCALE, intake.powerScale, 1e-9);
        assertEquals("transfer untouched until the intake is all the way down", 1, transfer.powerScale, 1e-9);

        for (int i = 0; i < 10; i++) pp.update(true, 0.02, intake, transfer);
        assertEquals(PowerPriority.MIN_SCALE, transfer.powerScale, 1e-9);

        for (int i = 0; i < 100; i++) pp.update(true, 0.02, intake, transfer);
        assertEquals("never below MIN_SCALE", PowerPriority.MIN_SCALE, transfer.powerScale, 1e-9);

        for (int i = 0; i < 10; i++) pp.update(false, 0.02, intake, transfer); // 0.2 s at 1.5/s = 0.3 motors back
        assertEquals(1 - 0.7 * (1 - PowerPriority.MIN_SCALE), transfer.powerScale, 1e-9);
        assertEquals(PowerPriority.MIN_SCALE, intake.powerScale, 1e-9);

        for (int i = 0; i < 200; i++) pp.update(false, 0.02, intake, transfer);
        assertEquals(1, intake.powerScale, 1e-9);
        assertEquals(1, transfer.powerScale, 1e-9);
    }

    @Test
    public void aScaleChangeIsAWriteEvenWhenThePowerHoldsStill() {
        List<Double> writes = new ArrayList<>();
        PriorityMotor m = motor(writes);
        m.power = 1;
        m.update();
        m.powerScale = 0.5;
        assertTrue(m.hasPendingWrite());
        m.update();
        assertEquals(0.5, writes.get(writes.size() - 1), 1e-9);
        assertTrue(!m.hasPendingWrite());
    }

    @Test
    public void aServoWaitingInTheQueueIsNotModelledAsMoving() throws InterruptedException {
        nPriorityServo s = new nPriorityServo(new Servo[]{fake(Servo.class, new ArrayList<>())}, "s",
                nPriorityServo.ServoType.AXON_MINI, 0, 1, 0.5, new boolean[]{false}, 1, 1);
        s.advanceModel();
        s.update(); // the start position is on the servo
        s.setTargetPos(0.9);
        Thread.sleep(60);
        s.advanceModel();
        assertEquals("not written yet: the servo hasn't been told to move", 0, s.getCurrentAngle(), 1e-9);
        assertTrue(!s.inPosition());

        s.update();
        Thread.sleep(60);
        s.advanceModel();
        assertTrue("written: now it moves", s.getCurrentAngle() > 0);
    }
}
