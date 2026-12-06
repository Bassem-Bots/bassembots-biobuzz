package org.firstinspires.ftc.teamcode.helpers;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.List;
import java.util.Locale;

/**
 * Decides whether the goal tipped, by comparing camera pictures from before the
 * shots with pictures from after them. Pure logic, no hardware (see TipJudgeTest).
 *
 * It does not need to know what a tipped goal looks like. It only asks whether the
 * goal's tags turned or moved since the "before" pictures, so the robot must not
 * drive between the two sets of pictures.
 *
 * When it cannot tell, the answer is UNKNOWN, and the autonomous then behaves as if
 * the goal did not tip.
 */
public final class TipJudge {

    public enum Verdict { TIPPED, NOT_TIPPED, UNKNOWN }

    // Only the newest "before" pictures are kept
    static final int BEFORE_PICTURES = 10;
    // A picture shows the goal "clearly" when at least half of its tags were found.
    // With fewer, the measured direction of the tags is not reliable.
    static final int CLEAR_PERCENT = 50;
    // The goal must be clear in this many "before" pictures to be judged at all
    static final int MIN_CLEAR_BEFORE = 5;
    // "The tags vanished" only means something if they were steadily in view before
    static final int STEADY_PERCENT = 80;
    static final int MIN_AFTER_PICTURES = 3;
    static final int MIN_CLEAR_AFTER = 2;

    private final ArrayDeque<List<GoalSighting>> before = new ArrayDeque<>();
    private final List<List<GoalSighting>> after = new ArrayList<>();

    private Verdict verdict = Verdict.UNKNOWN;
    private String reason = "not checked yet";

    /** One camera picture from before the shots: every goal tag group it showed. */
    public void addBefore(List<GoalSighting> picture) {
        before.addLast(picture);
        while (before.size() > BEFORE_PICTURES) {
            before.removeFirst();
        }
    }

    /** One camera picture from after the shots. */
    public void addAfter(List<GoalSighting> picture) {
        after.add(picture);
    }

    public int afterPictures() {
        return after.size();
    }

    /** Forgets the "after" pictures so the check can be run again. */
    public void clearAfter() {
        after.clear();
        verdict = Verdict.UNKNOWN;
        reason = "not checked yet";
    }

    /** Forgets everything. */
    public void reset() {
        before.clear();
        clearAfter();
    }

    public Verdict verdict() {
        return verdict;
    }

    /** Why the verdict is what it is, for the Driver Station. */
    public String reason() {
        return reason;
    }

    /** True when the "before" pictures are good enough for a check to work. */
    public boolean ready() {
        return goalName() != null;
    }

    /** One line saying how well the goal is in view in the "before" pictures. */
    public String beforeSummary() {
        String goal = goalName();
        if (goal == null) {
            return before.isEmpty()
                    ? "no camera pictures yet"
                    : "goal tags NOT clearly in view";
        }
        return String.format(Locale.US, "%s clear in %d of the last %d pictures",
                goal, sightings(before, goal, CLEAR_PERCENT).size(), before.size());
    }

    /**
     * @param tipAngleDeg          tipped if the tags turned at least this far
     * @param tipShiftIn           tipped if the goal opening moved at least this far
     * @param tippedWhenTagsVanish what to answer when the tags were steadily in
     *                             view before and are in none of the pictures after
     */
    public Verdict decide(double tipAngleDeg, double tipShiftIn, boolean tippedWhenTagsVanish) {
        String goal = goalName();
        if (goal == null) {
            return set(Verdict.UNKNOWN, "goal tags were not clearly in view before the shots");
        }
        if (after.size() < MIN_AFTER_PICTURES) {
            return set(Verdict.UNKNOWN,
                    "only " + after.size() + " camera pictures after the shots");
        }

        List<GoalSighting> then = sightings(before, goal, CLEAR_PERCENT);
        List<GoalSighting> nowAny = sightings(after, goal, 0);
        List<GoalSighting> now = sightings(after, goal, CLEAR_PERCENT);

        if (nowAny.isEmpty()) {
            int steady = 100 * sightings(before, goal, 0).size() / before.size();
            if (steady < STEADY_PERCENT) {
                return set(Verdict.UNKNOWN, goal + " tags gone, but they were"
                        + " flickering before the shots as well");
            }
            return set(tippedWhenTagsVanish ? Verdict.TIPPED : Verdict.UNKNOWN,
                    goal + " tags can no longer be seen");
        }
        if (now.size() < MIN_CLEAR_AFTER) {
            return set(Verdict.UNKNOWN, goal + " tags only partly in view after the shots");
        }

        double turned = angleBetweenDeg(typicalRotation(then), typicalRotation(now));
        double moved = distance(typicalPosition(then), typicalPosition(now));
        boolean tipped = turned >= tipAngleDeg || moved >= tipShiftIn;
        return set(tipped ? Verdict.TIPPED : Verdict.NOT_TIPPED, String.format(Locale.US,
                "%s turned %.0f deg, moved %.1f in", goal, turned, moved));
    }

    private Verdict set(Verdict newVerdict, String why) {
        verdict = newVerdict;
        reason = why;
        return verdict;
    }

    /**
     * The tag group being shot at: of the groups clearly in view before the shots,
     * the one closest to the shooting line. Null if there is none.
     */
    private String goalName() {
        List<String> names = new ArrayList<>();
        for (List<GoalSighting> picture : before) {
            for (GoalSighting sighting : picture) {
                if (!names.contains(sighting.name)) {
                    names.add(sighting.name);
                }
            }
        }

        String best = null;
        double bestOffCenter = Double.POSITIVE_INFINITY;
        for (String name : names) {
            List<GoalSighting> clear = sightings(before, name, CLEAR_PERCENT);
            if (clear.size() < MIN_CLEAR_BEFORE) {
                continue;
            }
            List<Double> offCenter = new ArrayList<>();
            for (GoalSighting sighting : clear) {
                offCenter.add(Math.abs(sighting.offCenterDeg));
            }
            double typical = median(offCenter);
            if (typical < bestOffCenter) {
                bestOffCenter = typical;
                best = name;
            }
        }
        return best;
    }

    private static List<GoalSighting> sightings(
            Iterable<List<GoalSighting>> pictures, String name, int minPercent) {
        List<GoalSighting> found = new ArrayList<>();
        for (List<GoalSighting> picture : pictures) {
            for (GoalSighting sighting : picture) {
                if (sighting.name.equals(name) && sighting.percentFound >= minPercent) {
                    found.add(sighting);
                }
            }
        }
        return found;
    }

    /** Middle value of each coordinate, so one bad picture does not move the answer. */
    private static double[] typicalPosition(List<GoalSighting> list) {
        List<Double> xs = new ArrayList<>();
        List<Double> ys = new ArrayList<>();
        List<Double> zs = new ArrayList<>();
        for (GoalSighting sighting : list) {
            xs.add(sighting.x);
            ys.add(sighting.y);
            zs.add(sighting.z);
        }
        return new double[] {median(xs), median(ys), median(zs)};
    }

    /**
     * The rotation that agrees best with all the others. A flat tag seen from far
     * away sometimes reads as tilted the wrong way for a picture or two; picking
     * the one most like the rest throws those out.
     */
    private static double[] typicalRotation(List<GoalSighting> list) {
        double[] best = list.get(0).rotation;
        double bestTotal = Double.POSITIVE_INFINITY;
        for (GoalSighting candidate : list) {
            double total = 0;
            for (GoalSighting other : list) {
                total += angleBetweenDeg(candidate.rotation, other.rotation);
            }
            if (total < bestTotal) {
                bestTotal = total;
                best = candidate.rotation;
            }
        }
        return best;
    }

    /** How far apart two rotations are: the single turn that takes one to the other. */
    static double angleBetweenDeg(double[] a, double[] b) {
        double trace = 0;
        for (int i = 0; i < 9; i++) {
            trace += a[i] * b[i];
        }
        double cos = Math.max(-1, Math.min(1, (trace - 1) / 2));
        return Math.toDegrees(Math.acos(cos));
    }

    private static double distance(double[] a, double[] b) {
        return Math.sqrt((a[0] - b[0]) * (a[0] - b[0])
                + (a[1] - b[1]) * (a[1] - b[1])
                + (a[2] - b[2]) * (a[2] - b[2]));
    }

    private static double median(List<Double> values) {
        List<Double> sorted = new ArrayList<>(values);
        Collections.sort(sorted);
        int middle = sorted.size() / 2;
        return sorted.size() % 2 == 1
                ? sorted.get(middle)
                : (sorted.get(middle - 1) + sorted.get(middle)) / 2;
    }
}
