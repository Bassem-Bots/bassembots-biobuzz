package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.config.RobotAimConfig;
import org.firstinspires.ftc.teamcode.helpers.RobotAimer.State;
import org.junit.Before;
import org.junit.Test;

public class RobotAimerTest {

    private static final long MS = 1_000_000L;

    private RobotAimer aimer;

    @Before
    public void settings() {
        RobotAimConfig.ENABLED = true;
        RobotAimConfig.TURN_SIGN = -1.0;
        RobotAimConfig.KP = 0.02;
        RobotAimConfig.MIN_TURN_POWER = 0.12;
        RobotAimConfig.MAX_TURN_POWER = 0.5;
        RobotAimConfig.LOCK_TOLERANCE_DEG = 1.5;
        RobotAimConfig.UNLOCK_TOLERANCE_DEG = 4.0;
        RobotAimConfig.LOCK_DWELL_MS = 150;
        RobotAimConfig.MAX_AIM_AGE_MS = 250;
        RobotAimConfig.LOCK_HOLD_MS = 1000;
        aimer = new RobotAimer();
    }

    @Test
    public void goalOnTheLeftTurnsTheRobotCounterClockwise() {
        aimer.update(true, true, 10, 20, 0);
        assertTrue(aimer.isTurning());
        assertEquals(-0.4, aimer.getTurn(), 1e-9);
        assertFalse(aimer.isReadyToFeed());
    }

    @Test
    public void goalOnTheRightTurnsTheRobotClockwise() {
        aimer.update(true, true, 10, -20, 0);
        assertEquals(0.4, aimer.getTurn(), 1e-9);
    }

    @Test
    public void turnPowerIsClampedBetweenMinAndMax() {
        assertEquals(-0.5, RobotAimer.turnPower(90), 1e-9);
        assertEquals(-0.12, RobotAimer.turnPower(3), 1e-9);
        assertEquals(0.0, RobotAimer.turnPower(1.0), 1e-9);
    }

    @Test
    public void locksOnlyAfterStayingLinedUpForTheDwell() {
        aimer.update(true, true, 10, 0.5, 0);
        assertFalse(aimer.isReadyToFeed());
        aimer.update(true, true, 10, 0.5, 100 * MS);
        assertFalse(aimer.isReadyToFeed());
        aimer.update(true, true, 10, 0.5, 160 * MS);
        assertTrue(aimer.isReadyToFeed());
        assertEquals(State.LOCKED, aimer.getState());
    }

    @Test
    public void swingingPastTheTargetRestartsTheDwell() {
        aimer.update(true, true, 10, 0.5, 0);
        aimer.update(true, true, 10, 5.0, 100 * MS);
        aimer.update(true, true, 10, 0.5, 200 * MS);
        aimer.update(true, true, 10, 0.5, 300 * MS);
        assertFalse(aimer.isReadyToFeed());
        aimer.update(true, true, 10, 0.5, 360 * MS);
        assertTrue(aimer.isReadyToFeed());
    }

    @Test
    public void noFeedWhenTheGoalWasNotSeenRecently() {
        aimer.update(true, true, 500, 0, 0);
        aimer.update(true, true, 500, 0, 500 * MS);
        assertFalse(aimer.isReadyToFeed());
        assertFalse(aimer.isTurning());
        assertEquals(State.SEARCHING, aimer.getState());
    }

    @Test
    public void noFeedWithoutAnyTarget() {
        aimer.update(true, false, Double.MAX_VALUE, 0, 0);
        assertFalse(aimer.isReadyToFeed());
        assertFalse(aimer.isTurning());
    }

    private void lock() {
        aimer.update(true, true, 10, 0, 0);
        aimer.update(true, true, 10, 0, 200 * MS);
        assertTrue(aimer.isReadyToFeed());
    }

    @Test
    public void lockSurvivesSmallBumpsAndBriefTagLoss() {
        lock();
        aimer.update(true, true, 600, 3.0, 300 * MS);
        assertTrue(aimer.isReadyToFeed());
    }

    @Test
    public void lockDropsWhenKnockedOffOrTheTagIsLostForTooLong() {
        lock();
        aimer.update(true, true, 10, 6.0, 300 * MS);
        assertFalse(aimer.isReadyToFeed());

        lock();
        aimer.update(true, true, 1500, 0, 400 * MS);
        assertFalse(aimer.isReadyToFeed());
    }

    @Test
    public void releasingShootDropsTheLock() {
        lock();
        aimer.update(false, true, 10, 0, 300 * MS);
        assertFalse(aimer.isReadyToFeed());
        assertFalse(aimer.isTurning());
        assertEquals(State.OFF, aimer.getState());
    }

    @Test
    public void whenDisabledFeedingIsNeverHeldBack() {
        RobotAimConfig.ENABLED = false;
        aimer.update(false, false, Double.MAX_VALUE, 0, 0);
        assertTrue(aimer.isReadyToFeed());
    }

    @Test
    public void badErrorValueNeverLocksOrTurns() {
        aimer.update(true, true, 10, Double.NaN, 0);
        assertFalse(aimer.isTurning());
        assertFalse(aimer.isReadyToFeed());
    }
}
