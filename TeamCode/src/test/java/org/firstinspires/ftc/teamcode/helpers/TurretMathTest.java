package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

public class TurretMathTest {

    @Before
    public void gains() {
        TurretConstants.kP = 0.02;
        TurretConstants.kD = 0.001;
        TurretConstants.kV = 0.0009;
        TurretConstants.kS = 0.07;
        TurretConstants.ANGLE_TOLERANCE_DEG = 0.5;
        TurretConstants.MAX_TRACK_POWER = 0.8;
        TurretConstants.HEADING_SIGN = 1;
        TurretConstants.BEARING_SIGN = 1;
        TurretConstants.BEARING_OFFSET_DEG = 0;
    }

    @Test
    public void aimRoundTrip() {
        assertEquals(45, TurretMath.fieldAimDeg(30, 10, 5), 1e-9);
        assertEquals(-5, TurretMath.turretTargetDeg(45, 50), 1e-9);
    }

    @Test
    public void wrapUsesEquivalentAngleInsideLimits() {
        assertEquals(-90, TurretMath.wrapIntoLimits(270, 0, -135, 180), 1e-9);
        assertEquals(100, TurretMath.wrapIntoLimits(100, 0, -135, 180), 1e-9);
    }

    @Test
    public void wrapClampsToNearerLimitInDeadZone() {
        assertEquals(180, TurretMath.wrapIntoLimits(-170, 0, -135, 180), 1e-9);
        assertEquals(-135, TurretMath.wrapIntoLimits(-140, 0, -135, 180), 1e-9);
    }

    @Test
    public void holdPowerTerms() {
        assertEquals(0.27, TurretMath.holdPower(10, 0, 0), 1e-9);     // kP*10 + kS
        assertEquals(0.004, TurretMath.holdPower(0.2, 0, 0), 1e-9);   // inside tolerance: no kS
        assertEquals(-0.57, TurretMath.holdPower(0, 0, -300), 1e-9);  // (kD + kV) * -300
        assertEquals(0.8, TurretMath.holdPower(100, 0, 0), 1e-9);     // clipped
    }

    @Test
    public void wrap180KeepsAnglesWithinHalfTurn() {
        assertEquals(0, TurretMath.wrap180(-360), 1e-9);
        assertEquals(-170, TurretMath.wrap180(190), 1e-9);
        assertEquals(170, TurretMath.wrap180(-190), 1e-9);
        assertEquals(170, TurretMath.wrap180(170), 1e-9);
    }

    // After the turret swings a full turn round, the same direction is measured
    // 360 degrees away. That must not move the aim.
    @Test
    public void blendAimIgnoresFullTurns() {
        assertEquals(170, TurretMath.blendAim(170, -190, 0.5), 1e-9);
        assertEquals(175, TurretMath.blendAim(170, -180, 0.5), 1e-9);
        assertEquals(15, TurretMath.blendAim(10, 20, 0.5), 1e-9);
    }

    @Test
    public void sameDirectionTellsWrappedFromClamped() {
        assertTrue(TurretMath.sameDirection(-135, 225));
        assertTrue(TurretMath.sameDirection(100, 100));
        assertFalse(TurretMath.sameDirection(180, 200));
    }
}
