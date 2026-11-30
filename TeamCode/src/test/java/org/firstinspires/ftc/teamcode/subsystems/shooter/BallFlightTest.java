package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Test;

public class BallFlightTest {
    static final double Z0 = 16, ZT = 59.55;
    final double rho = BallFlight.AIR_DENSITY, eta = BallFlight.EXIT_EFFICIENCY, spin = BallFlight.SPIN_RATIO;

    @After
    public void restore() {
        BallFlight.AIR_DENSITY = rho;
        BallFlight.EXIT_EFFICIENCY = eta;
        BallFlight.SPIN_RATIO = spin;
    }

    static double crossing(double pitch, double wheel) {
        double[] s = new double[BallFlight.N], out = new double[3];
        BallFlight.launch(s, 0, 0, Z0, 0, pitch, wheel, 0, 0, BallFlight.POLLEN);
        return BallFlight.crossDescending(s, ZT, BallFlight.POLLEN, out) ? out[0] : Double.NaN;
    }

    @Test
    public void inVacuumItIsTheParabola() {
        BallFlight.AIR_DENSITY = 0;
        double pitch = Math.toRadians(55), u = 0.5 * 450;
        double vx = u * Math.cos(pitch), vz = u * Math.sin(pitch), g = BallFlight.G;
        double t = (vz + Math.sqrt(vz * vz - 2 * g * (ZT - Z0))) / g; // later root: coming down
        assertEquals(vx * t, crossing(pitch, 450), 0.05);
    }

    @Test
    public void dragShortensTheShotAndBackspinLengthensIt() {
        double pitch = Math.toRadians(55);
        BallFlight.SPIN_RATIO = 0;
        double dragOnly = crossing(pitch, 500);
        BallFlight.AIR_DENSITY = 0;
        double vacuum = crossing(pitch, 500);
        BallFlight.AIR_DENSITY = rho;
        BallFlight.SPIN_RATIO = 0.8;
        double withBackspin = crossing(pitch, 500);
        assertTrue(dragOnly + " vs " + vacuum, dragOnly < vacuum - 1);
        assertTrue(withBackspin + " vs " + dragOnly, withBackspin > dragOnly + 1);
    }

    @Test
    public void undershooterTopspinShortensTheShotAndTheFitKeepsIt() {
        double pitch = Math.toRadians(55);
        BallFlight.SPIN_RATIO = 0;
        double dragOnly = crossing(pitch, 500);
        BallFlight.SPIN_RATIO = -0.8;
        double withTopspin = crossing(pitch, 500);
        assertTrue(withTopspin + " vs " + dragOnly, withTopspin < dragOnly - 1);

        BallFlight.Ball b = new BallFlight.Ball(2.8, 0.0243, 0.33, 0.5, 0.20);
        new ShotCalibration().add(withTopspin + ShotSolver.EXIT_RADIUS, 500, pitch, 0).fit(b, Z0, ZT);
        assertEquals("spin is pinned, and stays topspin", -0.8, BallFlight.SPIN_RATIO, 1e-6);
    }

    @Test
    public void calibrationRecoversTheExitEfficiency() {
        BallFlight.EXIT_EFFICIENCY = 0.56;
        double pitch = Math.toRadians(58), d = crossing(pitch, 430); // steep enough to reach the cell with either spin
        BallFlight.EXIT_EFFICIENCY = 0.5; // what we'd believe before calibrating
        assertEquals(0.56, BallFlight.calibrateExitEfficiency(d, Z0, ZT, 430, pitch, BallFlight.POLLEN), 0.002);
    }
}
