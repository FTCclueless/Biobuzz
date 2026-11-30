package org.firstinspires.ftc.teamcode.utils.priority;

import com.acmerobotics.dashboard.config.Config;

/**
 * Battery priority. While the top-priority load is short of volts (the flywheel at the battery's limit),
 * the motors below it give up power, lowest priority first, so the battery sags less and the shooter
 * keeps its speed. Each motor drops to MIN_SCALE before the next one starts; they come back slower
 * than they went, so a shot's recovery doesn't flicker them.
 */
@Config
public class PowerPriority {
    public static boolean ENABLED = true;
    /** Motors' worth of shedding per second while starved, and of restoring once not. */
    public static double SHED_PER_S = 5, RESTORE_PER_S = 1.5;
    /** Least share of its power a shed motor keeps: the transfer still has to feed the next ball. */
    public static double MIN_SCALE = 0.5;

    private double level = 0; // 0 = nothing shed, 1 = the lowest motor at MIN_SCALE, ...

    /** lowestFirst: the motors that give way, least important first. dt in seconds. */
    public void update(boolean starved, double dt, PriorityMotor... lowestFirst) {
        dt = Math.max(0, Math.min(0.1, dt)); // the first loop's dt spans since init
        level += (starved && ENABLED ? SHED_PER_S : -RESTORE_PER_S) * dt;
        level = Math.max(0, Math.min(lowestFirst.length, level));
        for (int i = 0; i < lowestFirst.length; i++) {
            lowestFirst[i].powerScale = 1 - Math.max(0, Math.min(1, level - i)) * (1 - MIN_SCALE);
        }
    }

    public double level() { return level; }
}
