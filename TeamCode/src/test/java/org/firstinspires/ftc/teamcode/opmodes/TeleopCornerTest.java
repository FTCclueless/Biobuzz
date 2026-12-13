package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.junit.Test;

public class TeleopCornerTest {
    @Test
    public void snapsToTheMeasuredAllianceCorner() {
        boolean wasRed = Globals.isRed;
        try {
            Globals.isRed = true;
            Pose2d red = Teleop.nearestCorner(new Pose2d(10, -3, 0.1)); // where the robot thinks it is doesn't matter
            assertEquals(62.91, red.x, 1e-9);
            assertEquals(-59.47, red.y, 1e-9);
            assertEquals(Math.PI / 2, red.heading, 1e-9);

            Globals.isRed = false;
            Pose2d blue = Teleop.nearestCorner(new Pose2d(0, 0, 0));
            assertEquals(-62.91, blue.x, 1e-9);
            assertEquals(59.47, blue.y, 1e-9);
            assertEquals(-Math.PI / 2, blue.heading, 1e-9);
        } finally {
            Globals.isRed = wasRed;
        }
    }

    @Test
    public void wallResetSnapsHeadingAndUsesTheFaceOnTheWall() {
        // Facing +y next to the +x wall: a side is on it. y and the snapped heading carry over.
        Pose2d side = Teleop.wallReset(new Pose2d(50, 10, Math.PI / 2 + 0.2), false);
        assertEquals(62.91, side.x, 1e-9);
        assertEquals(10, side.y, 1e-9);
        assertEquals(Math.PI / 2, side.heading, 1e-9);

        // Facing +y near the red alliance wall: backed onto it, the same spot the corner reset uses.
        Pose2d end = Teleop.wallReset(new Pose2d(10, -50, Math.PI / 2 - 0.3), true);
        assertEquals(10, end.x, 1e-9);
        assertEquals(-59.47, end.y, 1e-9);

        // Facing +x by the -x wall: end-on, back distance.
        Pose2d endOnX = Teleop.wallReset(new Pose2d(-60, 5, 0.1), false);
        assertEquals(-59.47, endOnX.x, 1e-9);
        assertEquals(0, endOnX.heading, 1e-9);
    }
}
