package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.helpers.TipJudge.Verdict;
import org.junit.Test;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

public class TipJudgeTest {

    private static final String GOAL = "RED SCORING";

    /** Rotation that leans the tags over by this many degrees (about the sideways axis). */
    private static double[] leaning(double deg) {
        double c = Math.cos(Math.toRadians(deg));
        double s = Math.sin(Math.toRadians(deg));
        return new double[] {1, 0, 0, 0, c, -s, 0, s, c};
    }

    private static GoalSighting sighting(String name, int percent, double offCenterDeg,
                                         double x, double y, double z, double leanDeg) {
        return new GoalSighting(name, percent, offCenterDeg, x, y, z, leaning(leanDeg));
    }

    /** The goal standing normally, straight ahead, 60 inches away. */
    private static List<GoalSighting> standing() {
        return Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 20, 0));
    }

    private static final List<GoalSighting> NOTHING = new ArrayList<>();

    private static TipJudge judgeWithGoalBefore() {
        TipJudge judge = new TipJudge();
        for (int i = 0; i < TipJudge.BEFORE_PICTURES; i++) {
            judge.addBefore(standing());
        }
        return judge;
    }

    private static Verdict decide(TipJudge judge, List<GoalSighting> afterPicture) {
        for (int i = 0; i < 6; i++) {
            judge.addAfter(afterPicture);
        }
        return judge.decide(30, 6, true);
    }

    @Test
    public void angleBetweenRotations() {
        // acos is touchy right at 0 and 180 degrees, so do not ask for more than this
        assertEquals(0, TipJudge.angleBetweenDeg(leaning(10), leaning(10)), 1e-3);
        assertEquals(70, TipJudge.angleBetweenDeg(leaning(10), leaning(80)), 1e-3);
        assertEquals(180, TipJudge.angleBetweenDeg(leaning(0), leaning(180)), 1e-3);
    }

    @Test
    public void untouchedGoalIsNotTipped() {
        TipJudge judge = judgeWithGoalBefore();
        assertTrue(judge.ready());
        // A little camera noise is not a tip
        assertEquals(Verdict.NOT_TIPPED, decide(judge,
                Collections.singletonList(sighting(GOAL, 100, 0, 0.5, 61, 20.5, 4))));
    }

    @Test
    public void goalThatTurnedIsTipped() {
        assertEquals(Verdict.TIPPED, decide(judgeWithGoalBefore(),
                Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 20, 60))));
    }

    @Test
    public void goalThatMovedIsTipped() {
        assertEquals(Verdict.TIPPED, decide(judgeWithGoalBefore(),
                Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 8, 0))));
    }

    @Test
    public void vanishedTagsFollowTheSetting() {
        TipJudge judge = judgeWithGoalBefore();
        for (int i = 0; i < 6; i++) {
            judge.addAfter(NOTHING);
        }
        assertEquals(Verdict.TIPPED, judge.decide(30, 6, true));
        assertEquals(Verdict.UNKNOWN, judge.decide(30, 6, false));
    }

    @Test
    public void vanishedTagsThatWereFlickeringAreUnknown() {
        TipJudge judge = new TipJudge();
        // In view in only 6 of the last 10 pictures
        for (int i = 0; i < TipJudge.BEFORE_PICTURES; i++) {
            judge.addBefore(i < 6 ? standing() : NOTHING);
        }
        assertEquals(Verdict.UNKNOWN, decide(judge, NOTHING));
    }

    @Test
    public void noGoalBeforeTheShotsIsUnknown() {
        TipJudge judge = new TipJudge();
        for (int i = 0; i < TipJudge.BEFORE_PICTURES; i++) {
            judge.addBefore(NOTHING);
        }
        assertFalse(judge.ready());
        assertEquals(Verdict.UNKNOWN,
                decide(judge, Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 20, 60))));
    }

    @Test
    public void tooFewPicturesAfterIsUnknown() {
        TipJudge judge = judgeWithGoalBefore();
        judge.addAfter(Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 20, 60)));
        assertEquals(Verdict.UNKNOWN, judge.decide(30, 6, true));
    }

    @Test
    public void goalOnlyPartlyInViewAfterIsUnknown() {
        // One tag of four: still there, but its direction cannot be trusted
        assertEquals(Verdict.UNKNOWN, decide(judgeWithGoalBefore(),
                Collections.singletonList(sighting(GOAL, 25, 0, 0, 60, 20, 60))));
    }

    @Test
    public void oneBadPictureDoesNotChangeTheAnswer() {
        TipJudge judge = judgeWithGoalBefore();
        for (int i = 0; i < 5; i++) {
            judge.addAfter(standing());
        }
        // A single picture reading the tags as leaning far over and far away
        judge.addAfter(Collections.singletonList(sighting(GOAL, 100, 0, 0, 90, 20, 50)));
        assertEquals(Verdict.NOT_TIPPED, judge.decide(30, 6, true));
    }

    @Test
    public void onlyTheGoalOnTheShootingLineCounts() {
        TipJudge judge = new TipJudge();
        GoalSighting ours = sighting(GOAL, 100, 2, 0, 60, 20, 0);
        GoalSighting other = sighting("BLUE SCORING", 100, 25, 30, 60, 20, 0);
        for (int i = 0; i < TipJudge.BEFORE_PICTURES; i++) {
            judge.addBefore(Arrays.asList(other, ours));
        }
        // The other goal falls over, ours does not
        GoalSighting otherTipped = sighting("BLUE SCORING", 100, 25, 30, 60, 8, 80);
        assertEquals(Verdict.NOT_TIPPED, decide(judge, Arrays.asList(otherTipped, ours)));
    }

    @Test
    public void onlyTheNewestBeforePicturesAreUsed() {
        TipJudge judge = new TipJudge();
        // The goal was moved into place while the robot waited: old pictures are dropped
        for (int i = 0; i < 30; i++) {
            judge.addBefore(Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 8, 70)));
        }
        for (int i = 0; i < TipJudge.BEFORE_PICTURES; i++) {
            judge.addBefore(standing());
        }
        assertEquals(Verdict.NOT_TIPPED, decide(judge, standing()));
    }

    @Test
    public void checkCanBeRunAgain() {
        TipJudge judge = judgeWithGoalBefore();
        assertEquals(Verdict.TIPPED, decide(judge,
                Collections.singletonList(sighting(GOAL, 100, 0, 0, 60, 20, 60))));
        judge.clearAfter();
        assertEquals(0, judge.afterPictures());
        assertEquals(Verdict.NOT_TIPPED, decide(judge, standing()));
    }
}
