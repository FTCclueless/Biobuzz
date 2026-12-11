package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.utils.Vector2;
import org.junit.Test;

import java.util.Collections;

public class BallTrackerTest {
    private static BallClusterer.Ball pollen(double conf) {
        return new BallClusterer.Ball(new Vector2(10, 10), BallClusterer.Type.POLLEN, conf);
    }

    @Test
    public void aConfidentDetectionCountsOnItsFirstFrame() {
        BallTracker t = new BallTracker();
        t.update(Collections.singletonList(pollen(0.9)), 0);
        assertEquals(1, t.confirmed().size());
    }

    @Test
    public void aWeakDetectionStillNeedsMinHitsFrames() {
        BallTracker t = new BallTracker();
        t.update(Collections.singletonList(pollen(0.5)), 0);
        assertEquals(0, t.confirmed().size());
        t.update(Collections.singletonList(pollen(0.5)), 55);
        assertEquals(1, t.confirmed().size());
    }
}
