package org.firstinspires.ftc.teamcode.subsystems.shooter;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.utils.Datalogger;

/**
 * One CSV row per ball fired, for ShotCalibration: /sdcard/FIRST/Datalogs/Shots_&lt;time&gt;.csv. A ball is the
 * Flywheel's own shot detection. feedDelay (s) is the first ball after the blocker opens: blocker open to that
 * ball leaving, which SotmBench tune turns into ShotSolver.FEED_LATENCY_S. The offset column is left blank: fill
 * in how far long (+) or short (-) each ball came down, then run {@code SotmBench fit <csv>} on a laptop.
 * Rows left blank are skipped by the fit.
 */
@Config
public class ShotLog {
    public static boolean ENABLED = false;

    private Datalogger log;
    private Datalogger.GenericField distance, wheel, launchDeg, offset, feedDelay, vx, vy, omega;
    private int lastShots = -1;
    private boolean wasOpen = false, firstAfterOpen = false;
    private long openNs = 0;

    /** Call every loop while shooting. Logs a row when the Flywheel counts a new shot; returns whether it did. */
    public boolean update(int totalShots, boolean blockerOpen, double turretToTarget, double filteredWheel, double launch,
                          double robotVx, double robotVy, double robotOmega) {
        long now = System.nanoTime();
        if (blockerOpen && !wasOpen) { openNs = now; firstAfterOpen = true; }
        wasOpen = blockerOpen;
        boolean shot = lastShots >= 0 && totalShots > lastShots;
        lastShots = totalShots;
        if (!ENABLED || !shot) return false;
        if (log == null) open();
        distance.set(turretToTarget);
        wheel.set(filteredWheel); // the filter still holds the speed from before the ball took its share
        launchDeg.set(Math.toDegrees(launch));
        offset.set("");
        feedDelay.set(firstAfterOpen ? String.valueOf((now - openNs) / 1e9) : "");
        firstAfterOpen = false;
        vx.set(robotVx);
        vy.set(robotVy);
        omega.set(robotOmega);
        log.writeLine();
        return true;
    }

    private void open() {
        distance = new Datalogger.GenericField("distance");
        wheel = new Datalogger.GenericField("wheel");
        launchDeg = new Datalogger.GenericField("launchDeg");
        offset = new Datalogger.GenericField("offset");
        feedDelay = new Datalogger.GenericField("feedDelay");
        vx = new Datalogger.GenericField("vx");
        vy = new Datalogger.GenericField("vy");
        omega = new Datalogger.GenericField("omega");
        log = new Datalogger.Builder()
                .setFilename("Shots_" + System.currentTimeMillis())
                .setAutoTimestamp(Datalogger.AutoTimestamp.DECIMAL_SECONDS)
                .setFields(distance, wheel, launchDeg, offset, feedDelay, vx, vy, omega)
                .build();
    }
}
