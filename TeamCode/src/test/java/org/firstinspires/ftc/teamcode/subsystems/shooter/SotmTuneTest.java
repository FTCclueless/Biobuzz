package org.firstinspires.ftc.teamcode.subsystems.shooter;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import java.io.File;
import java.io.PrintWriter;
import java.util.Locale;
import java.util.Random;

public class SotmTuneTest {
    /** A NoiseTester file with known noise, parked then driving a ramp to 40 in/s: the drive isn't noise. */
    @Test
    public void noiseIsReadBackFromANoiseTesterFile() throws Exception {
        File f = File.createTempFile("Noise_", ".csv");
        f.deleteOnExit();
        Random rng = new Random(3);
        try (PrintWriter p = new PrintWriter(f)) {
            p.println("Timestamp,phase,vx,vy,omega,wheelRaw,wheelTarget");
            double t = 0;
            for (int i = 0; i < 1200; i++) {
                t += 0.015 + 0.01 * rng.nextDouble();
                boolean driving = i >= 400;
                double v = driving ? Math.min(40, (i - 400) * 0.5) : 0;
                p.printf(Locale.US, "%.4f,%s,%.3f,%.3f,%.4f,%.2f,450%n", t, driving ? "driving" : "parked",
                        v + 3 * rng.nextGaussian(), 3 * rng.nextGaussian(), 0.04 * rng.nextGaussian(), 450 + 4 * rng.nextGaussian());
            }
        }
        double[] n = SotmBench.noise(SotmBench.columns(f.getPath()));
        assertEquals("velocity", 3, n[0], 0.3);
        assertEquals("heading rate", 0.04, n[1], 0.004);
        assertEquals("wheel", 4, n[2], 0.4);
        assertEquals("loop low", 0.0155, n[3], 0.001);
        assertEquals("loop high", 0.0245, n[4], 0.001);
    }
}
