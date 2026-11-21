package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretConstantsTest {

    // 435 RPM Yellow Jacket (383.6 ticks/rev) through a 20-tooth pinion on a 50-tooth ring
    @Test
    public void ticksPerTurretRevMatchesFiftyToTwentyGearing() {
        assertEquals(959.0, TurretConstants.TICKS_PER_TURRET_REV, 1e-9);
    }

    @Test
    public void ticksPerDegreeIsDerivedFromTheGearing() {
        assertEquals(959.0 / 360.0, TurretConstants.TICKS_PER_DEGREE, 1e-9);
    }
}
