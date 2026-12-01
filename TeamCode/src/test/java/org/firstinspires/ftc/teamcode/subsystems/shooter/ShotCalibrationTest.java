package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

import java.io.StringReader;

public class ShotCalibrationTest {
    static final double EXIT_Z = 16, TARGET_Z = 59.55;
    final double[] saved = {BallFlight.EXIT_EFFICIENCY, BallFlight.ETA_PER_WHEEL, BallFlight.ETA_PER_DEG,
            BallFlight.LAUNCH_OFFSET_DEG, BallFlight.SPIN_RATIO};
    final BallFlight.Ball nominal = copy(BallFlight.POLLEN), real = copy(BallFlight.POLLEN);

    @After
    public void restore() { nominal(); }

    static BallFlight.Ball copy(BallFlight.Ball p) {
        return new BallFlight.Ball(p.diameterIn, p.massKg, p.cd, p.clPerSpin, p.clMax);
    }

    void nominal() {
        BallFlight.EXIT_EFFICIENCY = saved[0];
        BallFlight.ETA_PER_WHEEL = saved[1];
        BallFlight.ETA_PER_DEG = saved[2];
        BallFlight.LAUNCH_OFFSET_DEG = saved[3];
        BallFlight.SPIN_RATIO = saved[4];
    }

    /** A robot the nominal model is wrong about: slower exit that rises with wheel speed, a hood reading
     *  1.5 deg low and a draggier ball. */
    double realCarry(double pitch, double wheel) {
        BallFlight.EXIT_EFFICIENCY = saved[0] * 0.92;
        BallFlight.ETA_PER_WHEEL = 2e-4;
        BallFlight.LAUNCH_OFFSET_DEG = 1.5;
        real.cd = nominal.cd * 1.15;
        double c = ShotCalibration.carry(pitch, wheel, real, EXIT_Z, TARGET_Z);
        nominal();
        return c;
    }

    /** The 30-ball session, noise-free, wheel set from the nominal model: the fit must make the model carry
     *  where the robot does, also at shots it never saw. */
    @Test
    public void recoversAKnownRobot() { recovers(saved[0]); }

    /** Starting from a guess so slow no shot reaches the rim (no slope for LM) must still get there. */
    @Test
    public void recoversFromAGuessThatFallsShort() { recovers(0.25); }

    void recovers(double startEta) {
        ShotCalibration cal = new ShotCalibration();
        double r = ShotSolver.EXIT_RADIUS;
        for (double d : new double[]{45, 70, 95, 120, 145})
            for (double deg : new double[]{62, 68, 74})
                for (int k = 0; k < 2; k++) {
                    double p = Math.toRadians(deg);
                    double w = ShotCalibration.speedFor((pp, ww) -> ShotCalibration.carry(pp, ww, nominal, EXIT_Z, TARGET_Z), p, d - r) + 10 * k;
                    double c = realCarry(p, w);
                    if (!Double.isNaN(c)) cal.add(d, w, p, c - (d - r));
                }
        assertTrue("shots " + cal.shots.size(), cal.shots.size() >= 25);

        BallFlight.Ball fitted = copy(BallFlight.POLLEN);
        BallFlight.EXIT_EFFICIENCY = startEta;
        assertTrue("start falls short", startEta >= saved[0] || Double.isNaN(ShotCalibration.carry(Math.toRadians(74), 500, fitted, EXIT_Z, TARGET_Z)));
        double rms = cal.fit(fitted, EXIT_Z, TARGET_Z);
        assertTrue("rms " + rms, rms < 0.5);

        double[][] heldOut = {{64, 430}, {71, 470}, {60, 500}}; // launch deg, wheel
        double[] fit = new double[heldOut.length];
        for (int i = 0; i < fit.length; i++) fit[i] = ShotCalibration.carry(Math.toRadians(heldOut[i][0]), heldOut[i][1], fitted, EXIT_Z, TARGET_Z);
        for (int i = 0; i < fit.length; i++) // after: realCarry leaves the statics nominal, not fitted
            assertEquals("held-out " + heldOut[i][0] + " deg " + heldOut[i][1], realCarry(Math.toRadians(heldOut[i][0]), heldOut[i][1]), fit[i], 1.0);
    }

    /** The ShotLog file as written (timestamp first, extra columns), with one offset not filled in yet. */
    @Test
    public void readsAShotLog() throws Exception {
        ShotCalibration c = ShotCalibration.fromCsv(new StringReader(
                "Timestamp,distance,wheel,launchDeg,offset,vx,vy,omega\n"
                        + "1.00,90.5,452,40,-2.5,0,0,0\n"
                        + "1.40,90.5,450,40,,0,0,0\n"));
        assertEquals(1, c.shots.size());
        ShotCalibration.Shot s = c.shots.get(0);
        assertEquals(90.5, s.distance, 0);
        assertEquals(452, s.wheel, 0);
        assertEquals(Math.toRadians(40), s.launch, 1e-12);
        assertEquals(-2.5, s.offset, 0);
    }
}
