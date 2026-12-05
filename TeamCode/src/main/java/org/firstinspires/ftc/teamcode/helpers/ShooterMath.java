package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Pure flywheel speed math. No hardware classes in here so it can be unit tested
 * on a laptop (see ShooterMathTest). All speeds are MOTOR rpm.
 */
public final class ShooterMath {

    private ShooterMath() {
    }

    public static double rpmToTicksPerSec(double rpm) {
        return rpm * ShooterConfig.SHOOTER_TICKS_PER_REV / 60.0;
    }

    public static double ticksPerSecToRpm(double ticksPerSec) {
        return ticksPerSec * 60.0 / ShooterConfig.SHOOTER_TICKS_PER_REV;
    }

    /**
     * Looks up the speed for a distance in a table, drawing a straight line between
     * neighbouring rows. Closer than the first row uses the first speed, further
     * than the last row uses the last speed.
     *
     * @param rangesIn distances in inches, smallest first
     * @param rpms     the speed for each distance, same length as rangesIn
     */
    public static double rpmForRange(double rangeIn, double[] rangesIn, double[] rpms) {
        int last = Math.min(rangesIn.length, rpms.length) - 1;
        if (last < 0) {
            return ShooterConfig.DEFAULT_SHOOT_RPM;
        }
        if (rangeIn <= rangesIn[0]) {
            return rpms[0];
        }
        if (rangeIn >= rangesIn[last]) {
            return rpms[last];
        }
        for (int i = 1; i <= last; i++) {
            if (rangeIn <= rangesIn[i]) {
                double span = rangesIn[i] - rangesIn[i - 1];
                double f = span > 0 ? (rangeIn - rangesIn[i - 1]) / span : 0;
                return rpms[i - 1] + f * (rpms[i] - rpms[i - 1]);
            }
        }
        return rpms[last];
    }

    /**
     * The flywheel speed to aim for right now.
     *
     * @param hasRange true once the camera has measured a distance to the goal tags
     * @param rangeIn  that distance in inches (the last one measured)
     * @param trimRpm  the driver's dpad adjustment
     */
    public static double targetRpm(boolean hasRange, double rangeIn, double trimRpm) {
        return targetRpm(hasRange, rangeIn, trimRpm, ShooterConfig.DEFAULT_SHOOT_RPM);
    }

    /**
     * Same as above, but the speed used when the distance table is off (or no distance
     * is known yet) is the given preset speed instead of DEFAULT_SHOOT_RPM.
     */
    public static double targetRpm(boolean hasRange, double rangeIn, double trimRpm,
                                   double presetRpm) {
        double base = ShooterConfig.USE_RANGE_FOR_SPEED && hasRange
                ? rpmForRange(rangeIn, ShooterConfig.RANGE_TABLE_IN, ShooterConfig.RANGE_TABLE_RPM)
                : presetRpm;
        return base + trimRpm;
    }

    /**
     * Soft start: the next speed to ask the motors for, on the way up to the target.
     * It rises by at most maxRiseRpm per call and never passes the target. Going
     * down is not limited. maxRiseRpm of 0 or less switches the ramp off.
     *
     * @param commandedRpm the speed asked for on the previous loop
     * @param maxRiseRpm   the most it may rise this loop (rpm per second x loop time)
     */
    public static double rampRpm(double commandedRpm, double targetRpm, double maxRiseRpm) {
        if (maxRiseRpm <= 0 || targetRpm <= commandedRpm) {
            return targetRpm;
        }
        return Math.min(targetRpm, commandedRpm + maxRiseRpm);
    }

    /** Moves the preset index by delta, stopping at the first and last preset. */
    public static int stepPreset(int index, int delta) {
        int count = Math.min(ShooterConfig.PRESET_ANGLES_DEG.length, ShooterConfig.PRESET_RPMS.length);
        return Math.max(0, Math.min(count - 1, index + delta));
    }

    /** Speed for a preset index. An index outside the table uses DEFAULT_SHOOT_RPM. */
    public static double presetRpm(int index) {
        if (index < 0 || index >= ShooterConfig.PRESET_RPMS.length) {
            return ShooterConfig.DEFAULT_SHOOT_RPM;
        }
        return ShooterConfig.PRESET_RPMS[index];
    }
}
