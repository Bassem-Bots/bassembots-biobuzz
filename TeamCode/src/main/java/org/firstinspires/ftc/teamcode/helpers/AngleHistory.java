package org.firstinspires.ftc.teamcode.helpers;

/**
 * Short history of turret angle and robot heading, so a camera frame can be
 * matched with where the turret and robot were when that frame was captured.
 */
public class AngleHistory {

    private final long[] times;
    private final double[] turret;
    private final double[] heading;

    private int count = 0;
    private int next = 0;

    public AngleHistory(int capacity) {
        times = new long[capacity];
        turret = new double[capacity];
        heading = new double[capacity];
    }

    /** Samples must be added in increasing time order. The oldest is dropped when full. */
    public void add(long nanos, double turretDeg, double headingDeg) {
        times[next] = nanos;
        turret[next] = turretDeg;
        heading[next] = headingDeg;
        next = (next + 1) % times.length;
        if (count < times.length) {
            count++;
        }
    }

    /** Forgets every sample. */
    public void clear() {
        count = 0;
        next = 0;
    }

    /**
     * @return {turretDeg, headingDeg} at the given time, interpolated between the
     *         two nearest samples and clamped to the oldest / newest sample.
     *         Null if nothing has been added yet.
     */
    public double[] at(long nanos) {
        if (count == 0) {
            return null;
        }

        int oldest = (next - count + times.length) % times.length;
        int newest = (next - 1 + times.length) % times.length;

        if (nanos <= times[oldest]) {
            return new double[]{turret[oldest], heading[oldest]};
        }
        if (nanos >= times[newest]) {
            return new double[]{turret[newest], heading[newest]};
        }

        // Walk back from the newest sample to the pair that surrounds the time
        int after = newest;
        for (int i = 1; i < count; i++) {
            int before = (after - 1 + times.length) % times.length;
            if (times[before] <= nanos) {
                long span = times[after] - times[before];
                double f = span > 0 ? (double) (nanos - times[before]) / span : 0;
                return new double[]{
                        turret[before] + f * (turret[after] - turret[before]),
                        heading[before] + f * (heading[after] - heading[before])};
            }
            after = before;
        }
        return new double[]{turret[oldest], heading[oldest]};
    }
}
