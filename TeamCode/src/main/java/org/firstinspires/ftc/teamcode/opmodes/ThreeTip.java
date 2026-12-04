package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

public abstract class ThreeTip extends PedroAutoBase {
    @Override
    protected String title() {
        return (red() ? "Red" : "Blue") + " Three Tip" + (vision() ? " Vision" : "");
    }

    @Override
    protected Pose startPose() {
        return p(53, 9.5, 90);
    }

    @Override
    //15.25 inch width (side to side)
    //14.75 front to back for the side plate not including the small bumpers at the front of the center-ized plate
    //11 & 9/16ths from the extended intake to middle of robot (x2 for pedro dimensions)
    //this isn't actually verified this is what ryan measured
    protected void route() {
        Pose start = startPose();
        Pose garden = p(8.22, 14.52, 270);
        Pose farShot = p(46.75, 120, 110);
        Pose farFlower = p(46.75, 128, 90);
        Pose partner = p(26, 135, 180);
        Pose nearShot = p(42, 18, 140);
        Pose flowerSpot = p(14.52, 46.78, 180);
        Pose parkSpot = p(12, 90, 90);
        Pose spillLook = p(28, 112, -40);
        Pose gardenControl1 = p(41.81, 18.42, 0);
        Pose gardenControl2 = p(30.62, 24.77, 0);
        Pose gardenControl3 = p(20.54, 27.05, 0);
        Pose gardenControl4 = p(12.7, 26.8, 0);
        Pose gardenControl5 = p(8.22, 22.52, 0);
        Pose farShotControl1 = p(8.22, 34.02, 0);
        Pose farShotControl2 = p(26.09, 53.65, 0);
        Pose farShotControl3 = p(24.2, 71.88, 0);
        Pose farShotControl4 = p(23.87, 90.95, 0);
        Pose farShotControl5 = p(35.58, 105.41, 0);
        Pose nearShotControl1 = p(26.77, 107.93, 0);
        Pose nearShotControl2 = p(27.62, 81.11, 0);
        Pose nearShotControl3 = p(28.76, 55.84, 0);
        Pose nearShotControl4 = p(31.43, 35.71, 0);
        Pose nearShotControl5 = p(36.84, 27.38, 0);
        Pose lookControl1 = p(28.67, 96.33, 0);
        Pose lookControl2 = p(29.35, 80.67, 0);
        Pose lookControl3 = p(30.65, 65, 0);
        Pose lookControl4 = p(32.42, 49.33, 0);
        Pose lookControl5 = p(37.33, 33.67, 0);
        Pose flowerControl1 = p(41.13, 20.98, 0);
        Pose flowerControl2 = p(40.25, 24.66, 0);
        Pose flowerControl3 = p(38.27, 26.14, 0);
        Pose flowerControl4 = p(34.06, 33.8, 0);
        Pose flowerControl5 = p(26.52, 46.78, 0);
        Pose backControl1 = p(22.52, 46.78, 0);
        Pose backControl2 = p(28.47, 41.98, 0);
        Pose backControl3 = p(32.87, 34.06, 0);
        Pose backControl4 = p(36.26, 29.52, 0);
        Pose backControl5 = p(39.13, 23.65, 0);
        Pose parkControl1 = p(37, 27, 0);
        Pose parkControl2 = p(32, 35.73, 0);
        Pose parkControl3 = p(27, 47.34, 0);
        Pose parkControl4 = p(22, 61.42, 0);
        Pose parkControl5 = p(17, 75.64, 0);

        follow(curve(start, gardenControl1, gardenControl2, gardenControl3, gardenControl4, gardenControl5, garden).heading(Interpolator.piecewise()
                .until(0.35, Interpolator.linear(facing(90), facing(180)))
                .until(0.7, Interpolator.linear(facing(180), facing(270)))
                .until(1, Interpolator.constant(facing(270)))));
        follow(curve(garden, farShotControl1, farShotControl2, farShotControl3, farShotControl4, farShotControl5, farShot).heading(Interpolator.piecewise()
                .until(0.15, Interpolator.constant(facing(270)))
                .until(0.38, Interpolator.linear(facing(270), facing(180)))
                .until(0.6, Interpolator.linear(facing(180), facing(110)))
                .until(1, Interpolator.constant(facing(110)))));
        volley();
        flower(true);
        follow(line(farShot, farFlower).linear(facing(110), facing(90)));
        pause(FLOWER_PICK_MS);
        flower(false);
        follow(line(farFlower, farShot).linear(facing(90), facing(110)));
        volley();
        if (vision() && chaseSpill(spillLook)) {
            driveTo(spillLook);
            follow(curve(spillLook, lookControl1, lookControl2, lookControl3, lookControl4, lookControl5, nearShot).heading(Interpolator.piecewise()
                .until(0.5, Interpolator.linear(facing(320), facing(230)))
                .until(1, Interpolator.linear(facing(230), facing(140)))));
        } else {
            follow(line(farShot, partner).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(110), facing(180)))
                .until(1, Interpolator.constant(facing(180)))));
            follow(curve(partner, nearShotControl1, nearShotControl2, nearShotControl3, nearShotControl4, nearShotControl5, nearShot).linear(facing(180), facing(140)));
        }
        volley();
        flower(true);
        follow(curve(nearShot, flowerControl1, flowerControl2, flowerControl3, flowerControl4, flowerControl5, flowerSpot).heading(Interpolator.piecewise()
                .until(0.5, Interpolator.constant(facing(140)))
                .until(0.9, Interpolator.linear(facing(140), facing(180)))
                .until(1, Interpolator.constant(facing(180)))));
        pause(FLOWER_PICK_MS);
        flower(false);
        follow(curve(flowerSpot, backControl1, backControl2, backControl3, backControl4, backControl5, nearShot).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(180), facing(140)))
                .until(1, Interpolator.constant(facing(140)))));
        volley();
        intakeOff();
        follow(curve(nearShot, parkControl1, parkControl2, parkControl3, parkControl4, parkControl5, parkSpot).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(140), facing(90)))
                .until(1, Interpolator.constant(facing(90)))));
    }
}
