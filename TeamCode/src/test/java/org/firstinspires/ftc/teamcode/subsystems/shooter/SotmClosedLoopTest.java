package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.junit.Assert.assertTrue;

import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.util.Locale;

/**
 * The solver in the loop against SotmSim's true robot: late, noisy odometry, servos slower and laggier
 * than modelled, a wheel that dips per ball, feed jitter, and a ball whose drag and lift differ from
 * the model and scatter shot to shot. SotmBench has the full sweeps; this keeps the headline numbers honest.
 */
public class SotmClosedLoopTest {
    double[] savedHood;
    double savedOffset;

    @Before
    public void setUp() {
        savedHood = SotmSim.centreHood();
        savedOffset = ShotSolver.TURRET_OFFSET_X;
        ShotSolver.TURRET_OFFSET_X = -4;
    }

    @After
    public void tearDown() {
        SotmSim.restoreHood(savedHood);
        ShotSolver.TURRET_OFFSET_X = savedOffset;
    }

    @Test
    public void physicsBeatsTheVirtualGoalAndNoSotmInTheLoop() {
        SotmSim.World w = new SotmSim.World();
        ShotTable2 table = SotmSim.measureTable(w);
        SotmSim.Result none = SotmSim.suite(SotmSim.Aim.NONE, w, table, 2, null);
        SotmSim.Result vg = SotmSim.suite(SotmSim.Aim.VIRTUAL_GOAL, w, table, 2, null);
        SotmSim.Result ph = SotmSim.suite(SotmSim.Aim.PHYSICS, w, table, 2, null);
        System.out.printf(Locale.US, "closed loop, %d runs each:%n  no SOTM       %s%n  virtual goal  %s%n  physics       %s%n",
                ph.runs, none.row(), vg.row(), ph.row());
        System.out.printf(Locale.US, "  physics solve %.3f ms mean, %.2f ms max, %.0f flight steps/solve%n",
                ph.meanSolveMs(), ph.maxSolve, ph.stepsPerSolve());
        assertTrue("physics hit " + ph.hitRate() + " vs virtual goal " + vg.hitRate(), ph.hitRate() > vg.hitRate());
        assertTrue("physics hit " + ph.hitRate() + " vs none " + none.hitRate(), ph.hitRate() > none.hitRate());
        assertTrue("physics accuracy " + ph.accuracy(), ph.accuracy() > MIN_ACCURACY);
        assertTrue("physics first shot " + ph.meanFirst() + " s", ph.meanFirst() < MAX_FIRST_S);
        assertTrue("physics mean miss " + ph.meanMiss() + " vs virtual goal " + vg.meanMiss(), ph.meanMiss() < vg.meanMiss());
        assertTrue("steps/solve " + ph.stepsPerSolve(), ph.stepsPerSolve() < 12000);
    }

    @Test
    public void aPerfectWorldIsHitDeadOn() {
        SotmSim.World w = SotmBench.perfect();
        ShotTable2 table = SotmSim.measureTable(w);
        SotmSim.Result[] per = new SotmSim.Result[SotmSim.scenarioCount()];
        SotmSim.Result[] ph = new SotmSim.Result[1];
        // Noise-free settings: instant servos need only the half loop until the ball leaves, no turret lead,
        // exact odometry needs no latency, filter or deadband, and the acceleration is real. No gate.
        SotmBench.with(SotmBench.m("AIM_LEAD_S", 0.01, "Turret.LEAD_LOOPS", 0, "MAX_EXPECTED_MISS", 1e9,
                "ODOMETRY_LATENCY_S", 0, "LOOP_WRITE_FRAC", 0, "VEL_DEADBAND", 0, "TRACK_ALPHA", 1, "TRACK_BETA", 0.3, "ACCEL_GAIN", 1),
                () -> ph[0] = SotmSim.suite(SotmSim.Aim.PHYSICS, w, table, 1, per));
        System.out.printf(Locale.US, "perfect world: physics %s%n", ph[0].row());
        for (int i = 0; i < per.length; i++) System.out.printf(Locale.US, "  %-24s %s%n", SotmSim.scenarioName(i), per[i].row());
        assertTrue("perfect-world median miss " + ph[0].pMiss(0.5), ph[0].pMiss(0.5) < 1.25);
        assertTrue("perfect-world worst miss " + ph[0].pMiss(1), ph[0].pMiss(1) < 4);
    }

    /** Straight down through the cell's centre plane: in within the 20 in width less the ball, out past it, and
     *  out when it comes down 4 in in front of the tipped 14 in face (it meets the face 8 in below its centre). */
    @Test
    public void theOpeningIsTheRealCell() {
        SotmSim.World w = new SotmSim.World();
        assertTrue(drop(w, 0, 0));
        assertTrue(drop(w, 6, 0));
        assertTrue(drop(w, 0, -2));
        assertTrue(!drop(w, 9, 0));
        assertTrue(!drop(w, 0, -4));
    }

    static boolean drop(SotmSim.World w, double dx, double dy) {
        double[] s = new double[BallFlight.N];
        s[0] = SotmSim.TARGET.x + dx; s[1] = SotmSim.TARGET.y + dy; s[2] = SotmSim.TARGET.z + 20; s[5] = -150;
        return SotmSim.throughOpening(w, s, BallFlight.POLLEN);
    }

    static double MIN_ACCURACY = 0.25, MAX_FIRST_S = 0.4; // tuned defaults give 36% and 0.18 s
}
