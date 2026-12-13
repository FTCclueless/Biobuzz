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
}
