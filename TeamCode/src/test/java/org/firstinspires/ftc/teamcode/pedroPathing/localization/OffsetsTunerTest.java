package org.firstinspires.ftc.teamcode.pedroPathing.localization;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

import java.util.Random;

public class OffsetsTunerTest {
    /** What a Pinpoint with zero offsets reports while the robot turns in place, wandering a little. */
    private static OffsetsTuner.Fit spin(double xPod, double yPod, int direction, double wander) {
        OffsetsTuner.Fit fit = new OffsetsTuner.Fit();
        Random rng = new Random(1);
        double x = 0, y = 0, heading = 0, d = direction * Math.toRadians(1);
        while (fit.turns() < 20) {
            fit.add(x + wander * rng.nextGaussian(), y + wander * rng.nextGaussian(),
                    Math.atan2(Math.sin(heading), Math.cos(heading)));
            // Turning d, a pod xPod left of centre rolls back xPod * d; one yPod forward rolls left yPod * d.
            double forward = -xPod * d, left = yPod * d, mid = heading + d / 2;
            x += forward * Math.cos(mid) - left * Math.sin(mid) + wander * 1e-3;
            y += forward * Math.sin(mid) + left * Math.cos(mid);
            heading += d;
        }
        return fit;
    }

    @Test
    public void recoversTheOffsetsTurningEitherWay() {
        for (int direction : new int[]{1, -1}) {
            OffsetsTuner.Fit fit = spin(5.40625, -2.5, direction, 0);
            assertEquals(5.40625, fit.xPodOffset(), 0.001);
            assertEquals(-2.5, fit.yPodOffset(), 0.001);
        }
    }

    @Test
    public void averagesOutWobbleAndDrift() {
        OffsetsTuner.Fit fit = spin(5.40625, -2.5, 1, 0.5);
        assertEquals(5.40625, fit.xPodOffset(), 0.1);
        assertEquals(-2.5, fit.yPodOffset(), 0.1);
    }
}
