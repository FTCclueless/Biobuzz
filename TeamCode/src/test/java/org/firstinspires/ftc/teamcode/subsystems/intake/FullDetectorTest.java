package org.firstinspires.ftc.teamcode.subsystems.intake;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FullDetectorTest {
    private static final long START = Intake.FULL_IGNORE_START_MS, HOLD = Intake.FULL_MS;

    @Test
    public void spinUpSpikeIsIgnored() {
        Intake.FullDetector d = new Intake.FullDetector();
        for (long t = 0; t < START; t += 10) assertFalse(d.update(() -> true, t));
    }

    @Test
    public void aBriefBumpIsNotFullButASustainedStallIs() {
        Intake.FullDetector d = new Intake.FullDetector();
        d.update(() -> false, 0);
        d.update(() -> true, START);                      // a ball squeezing through
        assertFalse(d.update(() -> false, START + HOLD / 2));
        d.update(() -> true, START + HOLD);               // the 4th ball stalls the roller
        assertFalse(d.update(() -> true, START + HOLD + HOLD / 2));
        assertTrue(d.update(() -> true, START + 2 * HOLD));
        assertTrue("stays full", d.update(() -> false, START + 3 * HOLD));
    }

    @Test
    public void restartingTheRollerClearsFull() {
        Intake.FullDetector d = new Intake.FullDetector();
        d.update(() -> true, 0);
        d.update(() -> true, START);
        assertTrue(d.update(() -> true, START + HOLD));
        d.reset();                                        // shot, stopped or reversed
        assertFalse(d.update(() -> false, 10_000));
    }
}
