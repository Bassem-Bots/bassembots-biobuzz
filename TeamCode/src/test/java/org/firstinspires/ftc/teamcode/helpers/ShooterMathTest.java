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

    @Test
    public void noReadingMeansCommandedButNotTurningForward() {
        assertTrue(ShooterMath.noSpeedReading(4000, 0, 1.2));
        assertTrue(ShooterMath.noSpeedReading(4000, -800, 1.2));   // encoder backwards
        assertFalse(ShooterMath.noSpeedReading(4000, 0, 0.5));     // still starting
        assertFalse(ShooterMath.noSpeedReading(4000, 3000, 5));
        assertFalse(ShooterMath.noSpeedReading(0, 0, 5));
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
        ShooterConfig.NOMINAL_BATTERY_VOLTS = 12.0;
        assertEquals(0.5, ShooterMath.openLoopPower(3000, 12.0), 1e-9);
        assertEquals(0.6, ShooterMath.openLoopPower(3000, 10.0), 1e-9);
        assertEquals(0.0, ShooterMath.openLoopPower(0, 12.0), 1e-9);
    }

    @Test
    public void openLoopPowerNeverExceedsFullAndSurvivesABadVoltageReading() {
        ShooterConfig.NOMINAL_BATTERY_VOLTS = 12.0;
        assertEquals(1.0, ShooterMath.openLoopPower(6000, 9.0), 1e-9);
        assertEquals(0.5, ShooterMath.openLoopPower(3000, 0.0), 1e-9);
        assertEquals(0.5, ShooterMath.openLoopPower(3000, Double.NaN), 1e-9);
    }
}
