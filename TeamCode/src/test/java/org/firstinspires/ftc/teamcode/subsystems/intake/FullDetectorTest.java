package org.firstinspires.ftc.teamcode.subsystems.intake;

import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class FullDetectorTest {
    private static final long START = Intake.FULL_IGNORE_START_MS, HOLD = Intake.FULL_MS;
    private static final double STALL = Intake.FULL_CURRENT_AMPS + 1, NORMAL = Intake.FULL_CURRENT_AMPS / 3;

    @Test
    public void spinUpSpikeIsIgnored() {
        Intake.FullDetector d = new Intake.FullDetector();
        for (long t = 0; t < START; t += 10) assertFalse(d.update(() -> STALL, 1, t));
    }

    @Test
    public void aBriefBumpIsNotFullButASustainedStallIs() {
        Intake.FullDetector d = new Intake.FullDetector();
        d.update(() -> NORMAL, 1, 0);
        d.update(() -> STALL, 1, START);                 // a ball squeezing through
        assertFalse(d.update(() -> NORMAL, 1, START + HOLD / 2));
        d.update(() -> STALL, 1, START + HOLD);          // the 4th ball stalls the roller
        assertFalse(d.update(() -> STALL, 1, START + HOLD + HOLD / 2));
        assertTrue(d.update(() -> STALL, 1, START + 2 * HOLD));
        assertTrue("stays full", d.update(() -> NORMAL, 1, START + 3 * HOLD));
    }

    @Test
    public void slowIntakeScalesTheThreshold() {
        Intake.FullDetector d = new Intake.FullDetector();
        double slowStall = STALL * 0.3;                  // stall current scales with power
        d.update(() -> slowStall, 0.3, 0);
        d.update(() -> slowStall, 0.3, START);
        assertTrue(d.update(() -> slowStall, 0.3, START + HOLD));
    }

    @Test
    public void restartingTheRollerClearsFull() {
        Intake.FullDetector d = new Intake.FullDetector();
        d.update(() -> STALL, 1, 0);
        d.update(() -> STALL, 1, START);
        assertTrue(d.update(() -> STALL, 1, START + HOLD));
        d.reset();                                       // shot, stopped or reversed
        assertFalse(d.update(() -> NORMAL, 1, 10_000));
    }
}
