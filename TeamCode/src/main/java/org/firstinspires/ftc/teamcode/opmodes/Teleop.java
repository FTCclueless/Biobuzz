package org.firstinspires.ftc.teamcode.opmodes;

import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_POSITION;
import static org.firstinspires.ftc.teamcode.utils.Globals.isRed;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.field.BiobuzzField;
import org.firstinspires.ftc.teamcode.subsystems.drive.RgbIndicatorLight.Color;
import org.firstinspires.ftc.teamcode.subsystems.intake.Intake;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Flywheel;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.ButtonToggle;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.Pose2d;
import org.firstinspires.ftc.teamcode.utils.RunMode;
import org.firstinspires.ftc.teamcode.utils.TelemetryUtil;
import org.firstinspires.ftc.teamcode.utils.Utils;

import java.util.Locale;

@Config
@TeleOp(name = "Aidens Tele")
public class Teleop extends LinearOpMode {
    public static boolean AUTO_INTAKE_SIDE = false;

    public void runOpMode() {
        Globals.RUNMODE = RunMode.TELEOP;
        Robot robot = new Robot(hardwareMap, true);

        robot.setStopChecker(this::isStopRequested);

        // Match the reference startup: automatic mode, with the blocker closed.
        robot.shooter.setManual(false);
        robot.shooter.setShooterBlocker(true);
        robot.drivetrain.light1.setColor(Color.RED);
        robot.intake.manualPivots = true;

        // Alliance and pose carry over from the last auto (nobody can touch the controllers in init).
        // No auto since the app started: alliance start pose of whatever side was last set.
        BiobuzzField.setSide(Globals.isRed ? BiobuzzField.Side.RED : BiobuzzField.Side.BLUE);
        Pose2d autoEnd = Globals.AUTO_ENDING_POSE;
        boolean fromAuto = autoEnd.x != 0 || autoEnd.y != 0 || autoEnd.heading != 0;
        robot.drivetrain.setPoseEstimate(fromAuto ? autoEnd.clone() : BiobuzzField.field().start());

        ButtonToggle lb1 = new ButtonToggle();
        ButtonToggle rb1 = new ButtonToggle();
        ButtonToggle lt1 = new ButtonToggle();
        ButtonToggle rt1 = new ButtonToggle();
        ButtonToggle rt2 = new ButtonToggle();
        ButtonToggle lt2 = new ButtonToggle();
        ButtonToggle xHold2 = new ButtonToggle();
        ButtonToggle a1 = new ButtonToggle();
        ButtonToggle x1 = new ButtonToggle();
        ButtonToggle y1 = new ButtonToggle();
        ButtonToggle b1 = new ButtonToggle();
        ButtonToggle bumpers1 = new ButtonToggle();
        ButtonToggle left1 = new ButtonToggle();
        ButtonToggle right1 = new ButtonToggle();
        ButtonToggle up1 = new ButtonToggle();
        ButtonToggle down1 = new ButtonToggle();

        ButtonToggle a2 = new ButtonToggle();
        ButtonToggle b2 = new ButtonToggle();
        ButtonToggle x2 = new ButtonToggle();
        ButtonToggle y2 = new ButtonToggle();
        ButtonToggle lb2 = new ButtonToggle();
        ButtonToggle back2 = new ButtonToggle();
        ButtonToggle down2 = new ButtonToggle();
        ButtonToggle left2 = new ButtonToggle();
        ButtonToggle up2 = new ButtonToggle();

        boolean intakeReversed = false;
        boolean resumeIntake = false;
        boolean lbUndo = false;
        boolean undoTransfer = false, undoSlow = false, undoReversed = false;
        Intake.State undoState = Intake.State.IDLE;
        Shooter.Dist lastPreset = null;
        boolean flywheelOn = false;
        boolean atSpeedRumble = false;
        boolean confirmation = true;
        final double triggerThresh = 0.2;

        while (opModeInInit()) {
            telemetry.addData("Alliance", Globals.isRed ? "RED" : "BLUE");
            telemetry.addData("Start pose from", fromAuto ? "last auto" : "alliance start (no auto run)");
            robot.sensors.update();
            robot.drivetrain.update();
            telemetry.addData("Pose", ROBOT_POSITION);
            TelemetryUtil.sendTelemetry();
            telemetry.update();
        }

        if (isStopRequested()) {
            robot.drivetrain.light1.off();
            return;
        }

        String lastPoseReset = "none";
        int poseResets = 0;
        while (!isStopRequested()) {
            boolean bothBumpers = gamepad1.left_bumper && gamepad1.right_bumper;
            if (bumpers1.isClicked(bothBumpers)) {
                if (lbUndo) {
                    robot.intake.transferOnIntake = undoTransfer;
                    robot.intake.slowIntake = undoSlow;
                    intakeReversed = undoReversed;
                    robot.intake.setRollerDirection(intakeReversed);
                    if (undoState == Intake.State.INTAKE) robot.intake.reqIntake(true);
                    else robot.intake.stop();
                    lbUndo = false;
                }
                robot.drivetrain.setPoseEstimate(nearestCorner(robot.drivetrain.getPoseEstimate()));
                gamepad1.rumble(200);
                lastPoseReset = "corner";
                poseResets++;
            }
            if (down2.isClicked(gamepad2.dpad_down)) Flywheel.velOffset -= 5;
            if (up2.isClicked(gamepad2.dpad_up)) Flywheel.velOffset += 5;
            if (lb2.isClicked(gamepad2.left_bumper)) {
                robot.drivetrain.setPoseEstimate(nearestCorner(robot.drivetrain.getPoseEstimate()));
                gamepad2.rumble(200);
                lastPoseReset = "corner";
                poseResets++;
            }
            boolean zeroX = xHold2.isClicked(x2.isHeld(gamepad2.x, 500)); // hold X half a second, once per hold
            if (zeroX) {
                robot.drivetrain.setPoseEstimate(new Pose2d(0, 0, 0));
                gamepad2.rumble(200);
                lastPoseReset = "zero";
                poseResets++;
            }
            boolean sideWall = left2.isClicked(gamepad2.dpad_left || gamepad2.dpad_right);
            if (sideWall) {
                robot.drivetrain.setPoseEstimate(Teleop.wallReset(robot.drivetrain.getPoseEstimate(), false));
                gamepad2.rumble(200);
                lastPoseReset = "side wall";
                poseResets++;
            }
            robot.drivetrain.drive(gamepad1);
            boolean autoIntakeSide = AUTO_INTAKE_SIDE;
            if (autoIntakeSide && robot.intake.state == Intake.State.INTAKE && intakeReversed) {
                intakeReversed = false;
                robot.intake.setRollerDirection(false);
            }

            if (lb1.isClicked(gamepad1.left_bumper) && !gamepad1.right_bumper) {
                undoState = robot.intake.state;
                undoTransfer = robot.intake.transferOnIntake;
                undoSlow = robot.intake.slowIntake;
                undoReversed = intakeReversed;
                lbUndo = true;
                boolean intakingForward = robot.intake.state == Intake.State.INTAKE && !intakeReversed;
                boolean withTransfer = !intakingForward || !robot.intake.transferOnIntake;
                robot.intake.transferOnIntake = withTransfer;
                robot.intake.slowIntake = !withTransfer;
                robot.intake.reqIntake(true);
                intakeReversed = false;
                robot.intake.setRollerDirection(intakeReversed);
            }
            if (!gamepad1.left_bumper) lbUndo = false;

            robot.intake.nudgeTransfer = gamepad1.right_stick_button;

            boolean flower1 = a1.isClicked(gamepad1.a && !gamepad1.start);
            boolean flower2 = lt2.isClicked(gamepad2.left_trigger > triggerThresh);
            if (flower1 || flower2) robot.intake.toggleFlower();

            boolean pivot1 = rt1.isClicked(gamepad1.right_trigger > triggerThresh);
            boolean pivot2 = rt2.isClicked(gamepad2.right_trigger > triggerThresh);
            if (pivot1 || pivot2) robot.intake.pivotsUp = !robot.intake.pivotsUp;

            if (left1.isClicked(gamepad1.dpad_left) | back2.isClicked(gamepad2.back)) { // | : both buttons track their edges
                Globals.isRed = !Globals.isRed;
                BiobuzzField.setSide(Globals.isRed ? BiobuzzField.Side.RED : BiobuzzField.Side.BLUE);
                gamepad1.rumble(Globals.isRed ? 600 : 200);
                gamepad2.rumble(Globals.isRed ? 600 : 200);
            }

            boolean latchChanged = false;
            if (right1.isClicked(gamepad1.dpad_right)) {
                Intake.transferIntakePower = Math.min(1, Math.round((Intake.transferIntakePower + 0.05) * 100) / 100.0);
                FtcDashboard.getInstance().updateConfig();
            }
            if (up1.isClicked(gamepad1.dpad_up)) {
                Shooter.latchBlockPos = Math.min(1, Math.round((Shooter.latchBlockPos + 0.01) * 100) / 100.0);
                latchChanged = true;
            }
            if (down1.isClicked(gamepad1.dpad_down)) {
                Shooter.latchBlockPos = Math.max(0, Math.round((Shooter.latchBlockPos - 0.01) * 100) / 100.0);
                latchChanged = true;
            }
            if (latchChanged) FtcDashboard.getInstance().updateConfig();

            if (a2.isClicked(gamepad2.a && !gamepad2.start)) {
                robot.intake.reqOff(true);
                robot.shooter.setShooterBlocker(true);
                robot.shooter.reqShoot(false);
                robot.shooter.reqAim(false);
                robot.shooter.reqStop(false);
                flywheelOn = false;
                atSpeedRumble = false;
                confirmation = true;
                lastPreset = null;
                robot.shooter.setManual(true);
                robot.shooter.turretTrackInManual = false;
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            }

            if (b2.isClicked(gamepad2.b && !gamepad2.start)) {
                robot.intake.reqOff(true);
                robot.shooter.setShooterBlocker(true);
                robot.shooter.reqShoot(false);
                robot.shooter.reqAim(false);
                robot.shooter.reqStop(false);
                flywheelOn = false;
                atSpeedRumble = false;
                confirmation = true;
                lastPreset = null;
                robot.shooter.setManual(false);
                robot.shooter.setShooter(Shooter.Dist.OFF);
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            }

            if (y2.isClicked(gamepad2.y)) {
                robot.intake.reqOff(true);
                robot.shooter.setShooterBlocker(true);
                robot.shooter.reqShoot(false);
                robot.shooter.reqAim(false);
                robot.shooter.reqStop(false);
                flywheelOn = false;
                atSpeedRumble = false;
                confirmation = true;
                lastPreset = null;
                robot.shooter.turretTrackInManual = true;
                robot.shooter.setManual(true);
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            }

            boolean reverseHeld = gamepad1.left_trigger > triggerThresh || gamepad2.left_stick_button;
            if (lt1.isClicked(reverseHeld)) {
                resumeIntake = robot.intake.state == Intake.State.INTAKE && !intakeReversed;
            }
            boolean reverseReleased = lt1.isReleased(reverseHeld);
            boolean shootHeld = gamepad1.right_bumper && !gamepad1.left_bumper && !reverseHeld;
            boolean shootReleased = rb1.isReleased(shootHeld);
            if (latchChanged && !shootHeld) robot.shooter.setShooterBlocker(true);
            Shooter.forceUpdateVelBool = gamepad2.right_bumper; // DECODE's hold-RB boost, at the table's fastest row
            if (gamepad2.right_bumper) Shooter.forceUpdateVel = robot.shooter.maxTableFlywheel();

            boolean preset1 = x1.isClicked(gamepad1.x);
            boolean preset2 = y1.isClicked(gamepad1.y);
            boolean preset3 = b1.isClicked(gamepad1.b && !gamepad1.start);
            Shooter.Dist picked = preset1 ? Shooter.Dist.CLOSE
                    : preset2 ? Shooter.Dist.MID
                    : preset3 ? Shooter.Dist.FAR : null;
            if (picked != null) {
                if (robot.shooter.state != Shooter.State.TEST) {
                    robot.shooter.reqShoot(false);
                    robot.shooter.reqAim(false);
                    robot.shooter.reqStop(false);
                    robot.shooter.setManual(true);
                    lastPreset = null;
                }
                if (picked == lastPreset) {
                    robot.shooter.setShooter(Shooter.Dist.OFF);
                    flywheelOn = false;
                    atSpeedRumble = false;
                    lastPreset = null;
                } else {
                    robot.shooter.setShooter(picked);
                    flywheelOn = true;
                    atSpeedRumble = true;
                    confirmation = true;
                    lastPreset = picked;
                }
            }

            if (robot.shooter.state == Shooter.State.TEST) {
                if (atSpeedRumble && confirmation) {
                    confirmation = false;
                } else if (atSpeedRumble && robot.shooter.atVel()) {
                    gamepad1.rumble(100);
                    gamepad2.rumble(100);
                    atSpeedRumble = false;
                }

                if (shootHeld) {
                    robot.shooter.manualShoot();
                } else if (shootReleased) {
                    robot.shooter.setShooterBlocker(true);
                    robot.intake.reqOff(true);
                }
            } else {
                if (robot.shooter.state == Shooter.State.IDLE) robot.shooter.reqAim(true);

                if (shootHeld) {
                    robot.shooter.manualShoot();
                } else if (shootReleased) {
                    robot.shooter.reqShoot(false);
                    robot.shooter.setShooterBlocker(true);
                    robot.intake.reqOff(true);
                    if (robot.shooter.state == Shooter.State.SHOOT) {
                        robot.shooter.reqStop(true);
                        robot.shooter.reqAim(true);
                    }
                }

                if (robot.shooter.state == Shooter.State.READY) {
                    if (confirmation) {
                        gamepad1.rumble(150);
                        gamepad2.rumble(150);
                        confirmation = false;
                    }
                } else {
                    confirmation = true;
                }
            }

            if (reverseHeld) robot.intake.eject();
            else if (reverseReleased) {
                if (resumeIntake) robot.intake.reqIntake(true);
                else robot.intake.stop();
            }

            robot.update();
            // While intaking, show the mode (LB switches it); otherwise the shooter state.
            robot.drivetrain.light1.setColor(robot.intake.state == Intake.State.INTAKE && !intakeReversed
                    ? (robot.intake.transferOnIntake ? Color.VIOLET : Color.WHITE) // intake + transfer : intake only
                    : shooterLightColor(robot.shooter.state));

            telemetry.addData("shooter state", robot.shooter.state);
            robot.shooter.updateBallTarget(); // IDLE doesn't refresh it, and the half can change while driving
            telemetry.addData("alliance", Globals.isRed ? "RED" : "BLUE");
            telemetry.addData("hive distance (in)", "%.1f", Math.hypot(robot.shooter.ballTarget.x - ROBOT_POSITION.x,
                    robot.shooter.ballTarget.y - ROBOT_POSITION.y));
            telemetry.addData("table velocity / hood", "%.0f in/s / %.2f",
                    robot.shooter.minFlywheelVelocity, robot.shooter.targetHoodAngle);
            telemetry.addData("flywheelOn (manual)", flywheelOn);
            telemetry.addData("flywheel adjust (gp2 dpad up/down)", "%+.0f", Flywheel.velOffset);
            telemetry.addData("flywheelAtVel", robot.shooter.atVel());
            telemetry.addData("turret", robot.shooter.turretKilled ? "KILLED (held at 0)" : "tracking");
            telemetry.addData("turret (deg)", "%.1f / %.1f%s", Math.toDegrees(robot.shooter.turret.getAngle()),
                    Math.toDegrees(robot.shooter.turret.getTargetAngle()), robot.shooter.turret.atLimit() ? "  AT LIMIT" : "");
            telemetry.addData("flywheel position", robot.shooter.flywheel.getRawPosition());
            telemetry.addData("flywheel vel", robot.shooter.flywheel.getRawVelocity());
            telemetry.addData("intake state", robot.intake.state);
            telemetry.addData("intake sides down", robot.intake.sidesDown());
            telemetry.addData("intakes (RT)", robot.intake.pivotsUp ? "up" : "down");
            telemetry.addData("alliance (dpad left)", Globals.isRed ? "RED" : "BLUE");
            telemetry.addData("transfer intake power (dpad right)", "%.2f", Intake.transferIntakePower);
            telemetry.addData("latch closed (dpad up/down)", "%.2f", Shooter.latchBlockPos);
            telemetry.addData("preset", lastPreset == null ? "none" : lastPreset);
            telemetry.addData("intakeReversed", intakeReversed);
            // The current intake exposes intakeMotor rather than the reference's roller.
            telemetry.addData("intakePower", robot.intake.intakeMotor.getPower());
            Pose2d p = robot.drivetrain.getPoseEstimate();
            // Count goes up but x/y don't change = the Pinpoint ignored the write; count stays = the press never arrived.
            telemetry.addData("pose resets", "%d (last: %s, %s)  gp2 dpad down: %b  LB: %b", poseResets, lastPoseReset,
                    robot.drivetrain.getPoseResetStatus(), gamepad2.dpad_down, gamepad2.left_bumper);
            telemetry.addData("x", "%.2f", p.x);
            telemetry.addData("y", "%.2f", p.y);
            telemetry.addData("hdg", "%.2f", p.heading);
            telemetry.update();
        }

        robot.drivetrain.light1.off();
        Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
        robot.waitWhile(() -> {
            Globals.AUTO_ENDING_POSE = Globals.ROBOT_POSITION.clone();
            return true;
        });
    }

    private static Color shooterLightColor(Shooter.State state) {
        switch (state) {
            case AIMING: return Color.YELLOW;
            case READY: return Color.GREEN;
            case SHOOT: return Color.BLUE;
            default: return Color.RED;
        }
    }

    /**
     * Gamepad 2 wall reset, as in DECODE: heading snaps to the nearest 90 deg and the robot is put against the
     * nearest wall on one axis (yWall: the alliance / rear walls, else the side walls), keeping the other coordinate.
     */
    static Pose2d wallReset(Pose2d p, boolean yWall) {
        double h = Math.round(Utils.headingClip(p.heading) / (Math.PI / 2)) * (Math.PI / 2);
        boolean endOn = yWall == (Math.abs(Math.sin(h)) > 0.5); // the robot's long axis points at the wall
        // shortcut: end-on assumes the back (not the front) is on the wall; measure center-to-front if drivers reset nose-first.
        double d = 72 - (endOn ? Globals.CENTER_TO_BACK : Globals.CENTER_TO_SIDE);
        return yWall ? new Pose2d(p.x, (p.y >= 0 ? 1 : -1) * d, h) : new Pose2d((p.x >= 0 ? 1 : -1) * d, p.y, h);
    }

    static Pose2d nearestCorner(Pose2d p) {
        boolean red = Globals.isRed;
        boolean plusX = red == Globals.RED_CORNER_PLUS_X;
        double x = (plusX ? 1 : -1) * (72 - Globals.CENTER_TO_SIDE);
        double y = (red ? -1 : 1) * (72 - Globals.CENTER_TO_BACK);
        double heading = red ? Math.PI / 2 : -Math.PI / 2;
        return new Pose2d(x, y, heading);
    }
}
