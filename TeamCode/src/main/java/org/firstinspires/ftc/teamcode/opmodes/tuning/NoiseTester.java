package org.firstinspires.ftc.teamcode.opmodes.tuning;

import static org.firstinspires.ftc.teamcode.utils.Globals.ROBOT_GLOBAL_VELOCITY;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.shooter.Shooter;
import org.firstinspires.ftc.teamcode.utils.Datalogger;
import org.firstinspires.ftc.teamcode.utils.Globals;
import org.firstinspires.ftc.teamcode.utils.RunMode;

/**
 * Measures the noise the shoot-on-the-move solver has to live with, for {@code SotmBench tune}: every loop it logs
 * the odometry velocity and the flywheel's raw speed to /sdcard/FIRST/Datalogs/Noise_&lt;time&gt;.csv, tagged
 * "parked" (sticks centred) or "driving". Wheel at WHEEL_VELOCITY, blocker closed, no balls.
 * Park 5 s, then drive straight across the field at a steady speed a few times.
 */
@Config
@TeleOp(name = "Noise Tester", group = "test")
public class NoiseTester extends LinearOpMode {
    public static double WHEEL_VELOCITY = 450;

    @Override
    public void runOpMode() {
        Globals.RUNMODE = RunMode.TESTER;
        Robot robot = new Robot(hardwareMap);
        robot.setStopChecker(this::isStopRequested);
        Shooter shooter = robot.shooter;
        if (shooter == null) {
            telemetry.addLine("The shooter is turned off in Robot.java; this tester needs its flywheel.");
            telemetry.update();
            waitForStart();
            return;
        }
        shooter.setManual(true);

        Datalogger.GenericField phase = new Datalogger.GenericField("phase"), vx = new Datalogger.GenericField("vx"),
                vy = new Datalogger.GenericField("vy"), omega = new Datalogger.GenericField("omega"),
                wheelRaw = new Datalogger.GenericField("wheelRaw"), wheelTarget = new Datalogger.GenericField("wheelTarget");
        Datalogger log = null;
        int parked = 0, driving = 0;

        telemetry.addLine("Noise Tester: after START the wheel spins up (no balls). Park 5 s, then drive straight");
        telemetry.addLine("across the field at a steady speed a few times. Stop, pull Noise_*.csv, run SotmBench tune.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            shooter.flywheel.setTargetVelocity(WHEEL_VELOCITY);
            shooter.setShooterBlocker(true);
            robot.drivetrain.drive(gamepad1);
            robot.update();

            boolean still = Math.abs(gamepad1.left_stick_x) < 0.05 && Math.abs(gamepad1.left_stick_y) < 0.05
                    && Math.abs(gamepad1.right_stick_x) < 0.05;
            if (log == null) log = new Datalogger.Builder()
                    .setFilename("Noise_" + System.currentTimeMillis())
                    .setAutoTimestamp(Datalogger.AutoTimestamp.DECIMAL_SECONDS)
                    .setFields(phase, vx, vy, omega, wheelRaw, wheelTarget)
                    .build();
            phase.set(still ? "parked" : "driving");
            vx.set(ROBOT_GLOBAL_VELOCITY.x);
            vy.set(ROBOT_GLOBAL_VELOCITY.y);
            omega.set(ROBOT_GLOBAL_VELOCITY.heading);
            wheelRaw.set(shooter.flywheel.getRawVelocity());
            wheelTarget.set(WHEEL_VELOCITY);
            log.writeLine();
            if (still) parked++; else driving++;

            telemetry.addData("samples parked / driving", "%d / %d  (want 250+ each)", parked, driving);
            telemetry.addData("wheel (in/s)", "%.0f / %.0f", shooter.flywheel.getRawVelocity(), WHEEL_VELOCITY);
            telemetry.update();
        }
    }
}
