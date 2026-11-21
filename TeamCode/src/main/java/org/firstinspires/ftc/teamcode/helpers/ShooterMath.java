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
        double base = ShooterConfig.USE_RANGE_FOR_SPEED && hasRange
                ? rpmForRange(rangeIn, ShooterConfig.RANGE_TABLE_IN, ShooterConfig.RANGE_TABLE_RPM)
                : ShooterConfig.DEFAULT_SHOOT_RPM;
        return base + trimRpm;
    }

    /**
     * Moves the commanded speed toward the target. Going up is limited to
     * SPINUP_RPM_PER_SEC so the battery is not hit all at once; going down is immediate.
     */
    public static double rampToward(double commandRpm, double targetRpm, double dtSec) {
        if (targetRpm <= commandRpm) {
            return targetRpm;
        }
        return Math.min(targetRpm, commandRpm + ShooterConfig.SPINUP_RPM_PER_SEC * dtSec);
    }

    /**
     * Motor power to use when the speed cannot be measured. Proportional to the
     * speed asked for, and raised when the battery is low so the wheel turns about
     * as fast as it would on a full one.
     */
    public static double openLoopPower(double commandRpm, double batteryVolts) {
        double volts = batteryVolts > 1.0 ? batteryVolts : ShooterConfig.NOMINAL_BATTERY_VOLTS;
        double power = commandRpm / ShooterConfig.SHOOTER_FREE_RPM
                * ShooterConfig.NOMINAL_BATTERY_VOLTS / volts;
        return Math.max(0, Math.min(1, power));
    }

    /** True when the flywheel is asked to spin and its measured speed is on target. */
    public static boolean withinTolerance(double targetRpm, double measuredRpm) {
        return targetRpm > 0
                && Math.abs(targetRpm - measuredRpm) <= ShooterConfig.READY_TOLERANCE_RPM;
    }

    /**
     * True when the flywheel has been told to spin for a while but the encoder shows
     * it standing still or turning backwards: the encoder cable is unplugged, in the
     * wrong port, or counting the wrong way. Speed control cannot work like that and
     * would run the motor flat out.
     */
    public static boolean noSpeedReading(
            double commandRpm, double measuredRpm, double secondsCommanded) {
        return commandRpm >= 500
                && measuredRpm < 50
                && secondsCommanded >= ShooterConfig.NO_READING_SEC;
    }
}
