package org.firstinspires.ftc.teamcode.opmodes;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertTrue;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Turret;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.Vector3;
import org.junit.Test;

public class AutoPlacementTest {
    @Test
    public void leaveSpotsMoveTowardTheCentreLine() {
        assertEquals(RedLeaveShoot.startPose().y + RedLeaveShoot.LEAVE_DISTANCE, RedLeaveShoot.shootSpot().y(), 1e-9);
        assertEquals(BlueLeaveShoot.startPose().y - BlueLeaveShoot.LEAVE_DISTANCE, BlueLeaveShoot.shootSpot().y(), 1e-9);
        assertEquals(0, RedLeaveShoot.shootSpot().x(), 1e-9);
    }

    @Test
    public void startPosesPutTheRightSideOnTheWall() {
        double w = Globals.ROBOT_WIDTH / 2, l = Globals.ROBOT_LENGTH / 2;
        for (Pose2d red : new Pose2d[]{RedLeaveShoot.startPose(), RedLeavePark.startPose(), RedCornerPark.startPose()}) {
            assertEquals(-72 + w, red.y, 1e-9);
            assertEquals(0, red.heading, 1e-9);
        }
        for (Pose2d blue : new Pose2d[]{BlueLeaveShoot.startPose(), BlueLeavePark.startPose(), BlueCornerPark.startPose()}) {
            assertEquals(72 - w, blue.y, 1e-9);
            assertEquals(Math.PI, blue.heading, 1e-9);
        }
        // Loading-zone corners, at each alliance's drivers' left (red -x, blue +x), back on the side wall,
        // and not in the LOADING ZONE (24..48 in from centre along the wall) at the start (G304.E).
        assertEquals(-72 + l, RedCornerPark.startPose().x, 1e-9);
        assertEquals(72 - l, BlueCornerPark.startPose().x, 1e-9);
        assertTrue(72 - 2 * l > 48);
    }

    @Test
    public void everyParkEndsInTheLoadingZone() {
        // The whole robot (length along the wall) must stay between the zone's seams, 24..48 in from centre.
        double l = Globals.ROBOT_LENGTH / 2;
        Pose[] ends = {RedCornerPark.parkEnd(), BlueCornerPark.parkEnd(), RedLeavePark.parkEnd(), BlueLeavePark.parkEnd()};
        for (Pose end : ends) {
            double ax = Math.abs(end.x());
            assertTrue("end x " + end.x(), ax - l >= 24 && ax + l <= 48);
        }
    }

    @Test
    public void parkPosesScoreLeaveAndPark() {
        // LOADING ZONE: 11 in deep off the alliance wall, between the seams 24 and 48 in from the drivers'-left
        // corner (red: x -48..-24, blue: x 24..48). The robot lies along the wall.
        for (BiobuzzField.Side s : BiobuzzField.Side.values()) {
            BiobuzzField.setSide(s);
            Pose p = BiobuzzField.field().park();
            double gap = 72 - Math.abs(p.y()) - Globals.ROBOT_WIDTH / 2; // robot edge to the alliance wall
            assertTrue(s + " touches the wall: no LEAVE", gap > 0.5);
            assertTrue(s + " misses the zone: no PARK", gap < 11 - 2);
            double ax = (s == BiobuzzField.Side.RED ? -1 : 1) * p.x();
            assertTrue(s + " wrong part of the wall", ax > 24 && ax < 48);
        }
        BiobuzzField.setSide(BiobuzzField.Side.RED);
    }

    @Test
    public void parkDrivesTheExtraInchPastThePose() {
        Pose2d s = RedLeavePark.startPose();
        Pose to = BiobuzzField.RED_PARK, end = RedLeavePark.parkEnd();
        double before = Math.hypot(to.x() - s.x, to.y() - s.y), after = Math.hypot(end.x() - s.x, end.y() - s.y);
        assertEquals(RedLeavePark.PARK_EXTRA_IN, after - before, 1e-9);
    }

    @Test
    public void bothShootSpotsAimInsideTheTurretWindowAtEitherCell() {
        // The robot's turret (TurretAngleTest changes these statics, so set them here).
        Turret.MIN_ANGLE = Math.toRadians(-180);
        Turret.MAX_ANGLE = Math.toRadians(90);
        Turret.LIMIT_MARGIN = Math.toRadians(5);
        Turret.ZERO_POSITION = 0.697;
        Turret.MAX_POSITION = 0.882;
        Turret.POSITION_PER_RADIAN = 1.0 / Math.toRadians(322);
        for (boolean red : new boolean[]{true, false}) {
            Pose spot = red ? RedLeaveShoot.shootSpot() : BlueLeaveShoot.shootSpot();
            for (int cell : new int[]{1, -1}) { // the hive tracker can pick either cell
                Vector3 hive = BiobuzzField.hiveCell(red, cell);
                double bearing = Math.atan2(hive.y - spot.y(), hive.x - spot.x());
                double want = Turret.fromFieldBearing(bearing, spot.heading());
                double got = Turret.clipAngle(want);
                assertTrue((red ? "red" : "blue") + " cell " + cell + " turret clipped: wants " + Math.toDegrees(want),
                        Math.abs(Math.atan2(Math.sin(got - want), Math.cos(got - want))) < 1e-6);
            }
        }
    }
}
