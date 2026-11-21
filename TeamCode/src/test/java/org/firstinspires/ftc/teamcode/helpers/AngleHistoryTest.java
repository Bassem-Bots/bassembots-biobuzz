package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertNull;

import org.junit.Test;

public class AngleHistoryTest {

    @Test
    public void emptyReturnsNull() {
        assertNull(new AngleHistory(8).at(0));
    }

    @Test
    public void interpolatesAndClamps() {
        AngleHistory h = new AngleHistory(8);
        h.add(0, 0, 0);
        h.add(10_000_000L, 10, 20);
        assertArrayEquals(new double[]{5, 10}, h.at(5_000_000L), 1e-9);
        assertArrayEquals(new double[]{0, 0}, h.at(-1), 1e-9);
        assertArrayEquals(new double[]{10, 20}, h.at(99_000_000L), 1e-9);
    }

    @Test
    public void overwritesOldestWhenFull() {
        AngleHistory h = new AngleHistory(2);
        h.add(0, 0, 0);
        h.add(10, 1, 1);
        h.add(20, 2, 2);
        assertArrayEquals(new double[]{1, 1}, h.at(0), 1e-9);
    }

    // After manual control the old samples are stale; a new frame must not be
    // interpolated against them.
    @Test
    public void clearForgetsOldSamples() {
        AngleHistory h = new AngleHistory(8);
        h.add(0, 0, 0);
        h.clear();
        assertNull(h.at(0));
        h.add(1_000_000_000L, 90, 45);
        assertArrayEquals(new double[]{90, 45}, h.at(500_000_000L), 1e-9);
    }
}
