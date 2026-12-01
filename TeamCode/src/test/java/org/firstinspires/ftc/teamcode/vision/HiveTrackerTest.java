package org.firstinspires.ftc.teamcode.vision;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.utils.Vector2;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class HiveTrackerTest {
    static ArducamAprilTags.Tag tag(int id, double z) {
        return new ArducamAprilTags.Tag(id, ArducamAprilTags.groupOf(id), null, 0, 0, z, new Vector2(0, 0), 50, 0);
    }

    static List<ArducamAprilTags.Tag> tags(ArducamAprilTags.Tag... t) { return new ArrayList<>(Arrays.asList(t)); }

    @Test
    public void theHigherCellIsUpAndOneCellIsJudgedAgainstThePivot() {
        HiveTracker h = new HiveTracker(null, true);
        h.observe(tags(tag(34, 30), tag(30, 50)), 0); // red audience low, red far high
        h.observe(tags(tag(34, 30), tag(30, 50)), HiveTracker.SETTLE_MS);
        assertEquals(-1, h.upSide());

        HiveTracker one = new HiveTracker(null, true);
        one.observe(tags(tag(35, HiveTracker.SPLIT_Z_IN + 5)), 0); // only the audience cell, above the pivot
        one.observe(tags(tag(35, HiveTracker.SPLIT_Z_IN + 5)), HiveTracker.SETTLE_MS);
        assertEquals(1, one.upSide());
    }

    @Test
    public void theOtherAllianceHiveIsIgnored() {
        HiveTracker h = new HiveTracker(null, true);
        h.observe(tags(tag(38, 60), tag(42, 20)), 0); // blue tags only
        h.observe(tags(tag(38, 60), tag(42, 20)), HiveTracker.SETTLE_MS);
        assertEquals(0, h.upSide());
    }

    @Test
    public void aFlipHoldsFireUntilItSettlesThenCountsOneTip() {
        HiveTracker h = new HiveTracker(null, false);
        h.observe(tags(tag(38, 50)), 0);
        h.observe(tags(tag(38, 50)), HiveTracker.SETTLE_MS); // blue audience up
        assertEquals(1, h.upSide());
        assertFalse(h.tipping());

        h.observe(tags(tag(38, 30), tag(42, 50)), 1000); // now the far cell reads higher
        assertTrue("seen flipping, not settled", h.tipping());
        assertEquals("still aiming where it was until it settles", 1, h.upSide());
        h.observe(Collections.<ArducamAprilTags.Tag>emptyList(), 1200); // out of view: keeps waiting
        assertTrue(h.tipping());
        h.observe(tags(tag(42, 50)), 1000 + HiveTracker.SETTLE_MS);
        assertEquals(-1, h.upSide());
        assertFalse(h.tipping());
        assertEquals(1, h.tipCount());
    }

    @Test
    public void aOneFrameGlitchIsNotATip() {
        HiveTracker h = new HiveTracker(null, true);
        h.observe(tags(tag(30, 50)), 0);
        h.observe(tags(tag(30, 50)), HiveTracker.SETTLE_MS);
        h.observe(tags(tag(30, 30)), 500); // one bad height
        h.observe(tags(tag(30, 50)), 520); // back: candidate dropped
        h.observe(tags(tag(30, 50)), 2000);
        assertEquals(-1, h.upSide());
        assertFalse(h.tipping());
        assertEquals(0, h.tipCount());
    }
}
