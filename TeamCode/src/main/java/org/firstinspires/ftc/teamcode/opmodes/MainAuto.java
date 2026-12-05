package org.firstinspires.ftc.teamcode.opmodes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.math.Pose;
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

public abstract class MainAuto extends PedroAutoBase {
    @Override
    protected String title() {
        return (red() ? "Red" : "Blue") + " Main Auto" + (vision() ? " Vision" : "");
    }

    @Override
    protected Pose startPose() {
        return p(53.7208, 7.75, 180);
    }

    @Override
    protected void route() {
        Pose start = startPose();
        Pose turnShot = p(51.2, 11.5, 158);
        Pose garden = p(14.52, 8.22, 180);
        Pose farShot = p(44, 120, 110);
        Pose farFlower = p(44, 129.5, 90);
        Pose wallTop = p(8.22, 125, 270);
        Pose wallBottom = p(8.22, 96.25, 270);
        Pose midShot = p(47, 118, 270);
        Pose flowerSpot = p(14.52, 47, 180);
        Pose nearShot = p(53.58, 18.12, 150);
        Pose parkSpot = p(9.19, 97, 90);
        Pose spillLook = p(28, 112, -40);
        // Staging points: square to the spot, on the straight line into it (see pushInto).
        // gardenStage puts the intake (~11.6 in ahead of centre) just past the 23 in garden strip.
        Pose gardenStage = p(38, 8.22, 180);
        Pose farFlowerStage = p(44, 120, 90);
        Pose flowerStage = p(26.52, 47, 180);
        Pose farShotControl1 = p(17.83, 27.7, 0);
        Pose farShotControl2 = p(20.29, 47.27, 0);
        Pose farShotControl3 = p(23.2, 66.12, 0);
        Pose farShotControl4 = p(24.8, 85.5, 0);
        Pose farShotControl5 = p(34.42, 102.75, 0);
        Pose flowerControl1 = p(39.38, 113.94, 0);
        Pose flowerControl2 = p(30.96, 111.96, 0);
        Pose flowerControl3 = p(29.18, 91.39, 0);
        Pose flowerControl4 = p(30.71, 63.57, 0);
        Pose nearShotControl1 = p(22.52, 47, 0);
        Pose nearShotControl2 = p(29.63, 40.8, 0);
        Pose nearShotControl3 = p(36.06, 32.49, 0);
        Pose nearShotControl4 = p(42.05, 28.87, 0);
        Pose nearShotControl5 = p(47.82, 23.3, 0);
        Pose parkControl1 = p(47.52, 22.63, 0);
        Pose parkControl2 = p(41.47, 27.25, 0);
        Pose parkControl3 = p(35.49, 32.45, 0);
        Pose parkControl4 = p(29.73, 40.62, 0);
        Pose parkControl5 = p(24.62, 54.8, 0);
        Pose parkControl6 = p(19.36, 67.67, 0);
        Pose parkControl7 = p(14.28, 82.41, 0);

        follow(line(start, turnShot).heading(Interpolator.piecewise()
                .until(0.4, Interpolator.constant(facing(180)))
                .until(1, Interpolator.linear(facing(180), facing(158)))));
        volley();
        follow(line(turnShot, gardenStage).heading(Interpolator.piecewise()
                .until(0.25, Interpolator.linear(facing(158), facing(180)))
                .until(1, Interpolator.constant(facing(180)))));
        pushInto(gardenStage, garden, GARDEN_PICK_MS);
        follow(curve(garden, farShotControl1, farShotControl2, farShotControl3, farShotControl4, farShotControl5, farShot).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(180), facing(110)))
                .until(1, Interpolator.constant(facing(110)))));
        flower(true);
        pause(350);
        volley();
        pushInto(farFlowerStage, farFlower, FLOWER_PICK_MS);
        follow(line(farFlower, farShot).linear(facing(90), facing(110)));
        volley();
        flower(false);
        if (vision() && chaseSpill(spillLook)) {
            driveTo(spillLook);
            driveTo(midShot);
        } else {
            follow(line(farShot, wallTop).heading(Interpolator.piecewise()
                .until(0.35, Interpolator.linear(facing(110), facing(180)))
                .until(0.7, Interpolator.linear(facing(180), facing(270)))
                .until(1, Interpolator.constant(facing(270)))));
            follow(line(wallTop, wallBottom).constant(facing(270)).with(Constants.foresightConfig.maxPathSpeed.at(0.25)));
            follow(line(wallBottom, midShot).constant(facing(270)));
        }
        volley();
        follow(curve(midShot, flowerControl1, flowerControl2, flowerControl3, flowerControl4, flowerStage).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(270), facing(180)))
                .until(1, Interpolator.constant(facing(180)))), 0.5, () -> flower(true));
        pushInto(flowerStage, flowerSpot, FLOWER_PICK_MS);
        follow(curve(flowerSpot, nearShotControl1, nearShotControl2, nearShotControl3, nearShotControl4, nearShotControl5, nearShot).heading(Interpolator.piecewise()
                .until(0.3, Interpolator.linear(facing(180), facing(150)))
                .until(1, Interpolator.constant(facing(150)))), 0.5, () -> flower(false));
        volley();
        intakeOff();
        follow(curve(nearShot, parkControl1, parkControl2, parkControl3, parkControl4, parkControl5, parkControl6, parkControl7, parkSpot).heading(Interpolator.piecewise()
                .until(0.5, Interpolator.constant(facing(150)))
                .until(0.9, Interpolator.linear(facing(150), facing(90)))
                .until(1, Interpolator.constant(facing(90)))));
    }
}
