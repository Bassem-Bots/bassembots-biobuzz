package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.junit.Before;
import org.junit.Test;

public class ShooterMathTest {

    private static final double[] IN = {40, 80, 120};
    private static final double[] RPM = {3200, 3800, 4400};

    @Before
    public void settings() {
        ShooterConfig.SPINUP_RPM_PER_SEC = 8000;
        ShooterConfig.READY_TOLERANCE_RPM = 100;
        ShooterConfig.NO_READING_SEC = 1.0;
    }

    @Test
    public void convertsBetweenRpmAndTicks() {
        assertEquals(2800, ShooterMath.rpmToTicksPerSec(6000), 1e-9);
        assertEquals(3000, ShooterMath.ticksPerSecToRpm(1400), 1e-9);
    }

    @Test
    public void rangeTableInterpolates() {
        assertEquals(3500, ShooterMath.rpmForRange(60, IN, RPM), 1e-9);
        assertEquals(3800, ShooterMath.rpmForRange(80, IN, RPM), 1e-9);
    }

    @Test
    public void rangeTableClampsOutsideItsEnds() {
        assertEquals(3200, ShooterMath.rpmForRange(20, IN, RPM), 1e-9);
        assertEquals(4400, ShooterMath.rpmForRange(200, IN, RPM), 1e-9);
    }

    @Test
    public void rampRisesAtTheLimitAndDropsAtOnce() {
        assertEquals(2000, ShooterMath.rampToward(0, 4000, 0.25), 1e-9);
        assertEquals(4000, ShooterMath.rampToward(3900, 4000, 0.25), 1e-9);
        assertEquals(3000, ShooterMath.rampToward(4000, 3000, 0.01), 1e-9);
    }

    @Test
    public void readyOnlyInsideTolerance() {
        assertTrue(ShooterMath.withinTolerance(4000, 3920));
        assertFalse(ShooterMath.withinTolerance(4000, 3880));
        assertFalse(ShooterMath.withinTolerance(0, 0));
    }

    // "No reading" is judged from whether the encoder COUNTS at all, not from the
    // speed: a heavy flywheel starts slowly, and a slow start is not a missing cable.
    @Test
    public void noReadingMeansCommandedButTheEncoderDidNotCountForward() {
        ShooterConfig.NO_READING_SEC = 2.0;
        assertTrue(ShooterMath.noSpeedReading(1500, 0, 2.5));      // cable out
        assertTrue(ShooterMath.noSpeedReading(1500, -400, 2.5));   // counting backwards
        assertFalse(ShooterMath.noSpeedReading(1500, 0, 1.0));     // too early to say
        assertFalse(ShooterMath.noSpeedReading(1500, 60, 2.5));    // turning slowly: fine
        assertFalse(ShooterMath.noSpeedReading(0, 0, 9));          // not asked to spin
    }

    @Test
    public void targetUsesTheDefaultUntilRangeModeIsOnAndATagWasSeen() {
        ShooterConfig.DEFAULT_SHOOT_RPM = 4000;
        ShooterConfig.RANGE_TABLE_IN = new double[]{40, 80, 120};
        ShooterConfig.RANGE_TABLE_RPM = new double[]{3200, 3800, 4400};

        ShooterConfig.USE_RANGE_FOR_SPEED = false;
        assertEquals(4100, ShooterMath.targetRpm(true, 60, 100), 1e-9);

        ShooterConfig.USE_RANGE_FOR_SPEED = true;
        assertEquals(4000, ShooterMath.targetRpm(false, 60, 0), 1e-9);   // no tag seen yet
        assertEquals(3500, ShooterMath.targetRpm(true, 60, 0), 1e-9);
        assertEquals(3400, ShooterMath.targetRpm(true, 60, -100), 1e-9); // driver trim
    }

    // Fallback when the flywheel speed cannot be measured: plain power, raised as
    // the battery sags so the wheel turns about as fast on a low battery.
    @Test
    public void openLoopPowerScalesWithSpeedAndBatteryVoltage() {
        ShooterConfig.OPEN_LOOP_MAX_POWER = 1.0;
        ShooterConfig.NOMINAL_BATTERY_VOLTS = 12.0;
        assertEquals(0.5, ShooterMath.openLoopPower(3000, 12.0), 1e-9);
        assertEquals(0.6, ShooterMath.openLoopPower(3000, 10.0), 1e-9);
        assertEquals(0.0, ShooterMath.openLoopPower(0, 12.0), 1e-9);
    }

    @Test
    public void openLoopPowerNeverExceedsFullAndSurvivesABadVoltageReading() {
        ShooterConfig.OPEN_LOOP_MAX_POWER = 1.0;
        ShooterConfig.NOMINAL_BATTERY_VOLTS = 12.0;
        assertEquals(1.0, ShooterMath.openLoopPower(6000, 9.0), 1e-9);
        assertEquals(0.5, ShooterMath.openLoopPower(3000, 0.0), 1e-9);
        assertEquals(0.5, ShooterMath.openLoopPower(3000, Double.NaN), 1e-9);
    }

    // A sagging battery means the motor is already overloaded. Pushing harder to
    // make up for it overheats the motor, so the boost and the power are both capped.
    @Test
    public void openLoopPowerIsCappedAndTheLowBatteryBoostIsLimited() {
        ShooterConfig.NOMINAL_BATTERY_VOLTS = 12.0;
        ShooterConfig.OPEN_LOOP_MAX_POWER = 0.6;
        assertEquals(0.6, ShooterMath.openLoopPower(6000, 12.0), 1e-9);   // capped
        assertEquals(0.3, ShooterMath.openLoopPower(1500, 6.0), 1e-9);    // boost at most 1.2x
    }

    @Test
    public void overloadTripsOnlyAfterSustainedHighCurrent() {
        ShooterConfig.MAX_FLYWHEEL_AMPS = 7.0;
        ShooterConfig.OVERLOAD_SEC = 4.0;
        assertTrue(ShooterMath.overloadTripped(8.0, 4.5));
        assertFalse(ShooterMath.overloadTripped(8.0, 2.0));   // spin-up surge is allowed
        assertFalse(ShooterMath.overloadTripped(5.0, 30.0));
    }

    // Heat estimate: rises with the square of the current above what the motor can
    // carry all day, falls when the current is below that. Never negative.
    @Test
    public void heatBuildsAboveTheContinuousCurrentAndDrainsBelowIt() {
        ShooterConfig.CONTINUOUS_AMPS = 3.0;
        assertEquals(40.0, ShooterMath.heatAfter(0, 7.0, 1.0), 1e-9);    // 49 - 9
        assertEquals(100.0, ShooterMath.heatAfter(100, 3.0, 5.0), 1e-9); // holds level
        assertEquals(82.0, ShooterMath.heatAfter(100, 0.0, 2.0), 1e-9);  // cools at 9 per second
        assertEquals(0.0, ShooterMath.heatAfter(5, 0.0, 10.0), 1e-9);    // never below zero
    }

    // Told to spin, not turning, and drawing real current = jammed. Keep pushing and
    // the motor cooks, so this must stop it rather than fall back to plain power.
    @Test
    public void stalledMeansNoMovementWhileDrawingCurrent() {
        ShooterConfig.NO_READING_SEC = 2.0;
        ShooterConfig.STALL_AMPS = 4.0;
        assertTrue(ShooterMath.stalled(3500, 0, 2.5, 6.0));
        assertFalse(ShooterMath.stalled(3500, 0, 2.5, 1.0));    // low current: just no encoder signal
        assertFalse(ShooterMath.stalled(3500, 500, 2.5, 6.0));  // turning
        assertFalse(ShooterMath.stalled(3500, 0, 1.0, 6.0));    // too early to say
    }
}
