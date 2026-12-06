package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.junit.Test;

public class ShooterMathTest {

    private static final double[] IN = {40, 80, 120};
    private static final double[] RPM = {3200, 3800, 4400};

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

    @Test
    public void presetsAreTheRequestedSpeeds() {
        ShooterConfig.PRESET_ANGLES_DEG = new double[]{0, 15, 55};
        ShooterConfig.PRESET_RPMS = new double[]{2500, 2550, 2700};
        assertEquals(2500, ShooterMath.presetRpm(0), 1e-9);
        assertEquals(2550, ShooterMath.presetRpm(1), 1e-9);
        assertEquals(2700, ShooterMath.presetRpm(2), 1e-9);
    }

    @Test
    public void presetStepStopsAtTheEnds() {
        ShooterConfig.PRESET_ANGLES_DEG = new double[]{0, 15, 55};
        ShooterConfig.PRESET_RPMS = new double[]{2500, 2550, 2700};
        assertEquals(1, ShooterMath.stepPreset(0, 1));
        assertEquals(2, ShooterMath.stepPreset(1, 1));
        assertEquals(2, ShooterMath.stepPreset(2, 1));
        assertEquals(0, ShooterMath.stepPreset(0, -1));
    }

    @Test
    public void distanceIsStraightLineToTheGoal() {
        assertEquals(50, ShooterMath.distanceIn(88, 88, 128, 118), 1e-9);
        assertEquals(0, ShooterMath.distanceIn(10, 10, 10, 10), 1e-9);
    }

    @Test
    public void fitLineFindsTheSlopeAndIntercept() {
        double[] line = ShooterMath.fitLine(IN, RPM);
        assertEquals(15, line[0], 1e-9);
        assertEquals(2600, line[1], 1e-9);
    }

    @Test
    public void fitLineAveragesNoisyPoints() {
        double[] in = {40, 80, 120};
        double[] rpm = {3300, 3700, 4400};
        // The line does not pass through every point, but is the best fit
        assertEquals(3800, ShooterMath.rpmForRangeFit(80, in, rpm), 1e-6);
        assertEquals(4350, ShooterMath.rpmForRangeFit(120, in, rpm), 1e-6);
    }

    @Test
    public void fitLineHandlesDegenerateTables() {
        ShooterConfig.DEFAULT_SHOOT_RPM = 4000;
        assertEquals(4000, ShooterMath.rpmForRangeFit(50, new double[0], new double[0]), 1e-9);
        assertEquals(3000, ShooterMath.rpmForRangeFit(50, new double[]{60}, new double[]{3000}), 1e-9);
        assertEquals(3500, ShooterMath.rpmForRangeFit(50, new double[]{60, 60}, new double[]{3000, 4000}), 1e-9);
    }

    @Test
    public void targetUsesTheFitWhenSwitchedOn() {
        ShooterConfig.RANGE_TABLE_IN = new double[]{40, 80, 120};
        ShooterConfig.RANGE_TABLE_RPM = new double[]{3300, 3700, 4400};
        ShooterConfig.USE_RANGE_FOR_SPEED = true;
        ShooterConfig.USE_LINEAR_FIT = true;
        assertEquals(3800, ShooterMath.targetRpm(true, 80, 0), 1e-6);
        ShooterConfig.USE_LINEAR_FIT = false;
        assertEquals(3700, ShooterMath.targetRpm(true, 80, 0), 1e-9);
        ShooterConfig.USE_LINEAR_FIT = true;
    }

    @Test
    public void rampRisesByAtMostTheStepAndStopsAtTheTarget() {
        assertEquals(50, ShooterMath.rampRpm(0, 2500, 50), 1e-9);
        assertEquals(2450, ShooterMath.rampRpm(2400, 2500, 50), 1e-9);
        assertEquals(2500, ShooterMath.rampRpm(2480, 2500, 50), 1e-9);
        assertEquals(2500, ShooterMath.rampRpm(2500, 2500, 50), 1e-9);
    }

    @Test
    public void rampDoesNotSlowDownALowerTarget() {
        assertEquals(2000, ShooterMath.rampRpm(2500, 2000, 50), 1e-9);
    }

    @Test
    public void rampIsOffWhenTheStepIsZeroOrLess() {
        assertEquals(2500, ShooterMath.rampRpm(0, 2500, 0), 1e-9);
        assertEquals(2500, ShooterMath.rampRpm(0, 2500, -1), 1e-9);
    }

    @Test
    public void rampReachesTheTargetInTheExpectedTime() {
        // 2500 rpm/sec at 50 loops a second = 50 rpm a loop: 2500 rpm takes 1 second
        double commanded = 0;
        int loops = 0;
        while (commanded < 2500) {
            commanded = ShooterMath.rampRpm(commanded, 2500, 2500 * 0.02);
            loops++;
        }
        assertEquals(50, loops);
    }

    @Test
    public void presetIsTheBaseSpeedWhenTheTableIsOff() {
        ShooterConfig.USE_RANGE_FOR_SPEED = false;
        assertEquals(2650, ShooterMath.targetRpm(true, 60, 100, 2550), 1e-9);
    }
}
