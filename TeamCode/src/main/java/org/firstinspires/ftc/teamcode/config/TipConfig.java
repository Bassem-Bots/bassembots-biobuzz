package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * GOAL TIP CHECK SETTINGS. In the "Hive Side Tip Check" autonomous
 * (auto/red/HiveTip.java) the camera looks at the goal's tags before the first
 * shots and again after them. If the goal has tipped, the second ("assurance")
 * shots are skipped and the collected balls stay in the robot.
 *
 * The numbers below are starting guesses. After the first shots the "Tip check"
 * line on the Driver Station shows how far the camera measured the goal turning
 * and moving: use those readings to set them.
 */
@Config
public class TipConfig {

    // false = never check: the camera is not used and the autonomous always fires
    // the assurance shots, exactly as it did before the tip check existed
    public static boolean ENABLED = true;

    // The goal counts as TIPPED when its tags have turned at least this many
    // degrees from where they were before the shots ...
    public static double TIP_ANGLE_DEG = 30;

    // ... or when the goal opening has moved at least this many inches.
    // Too low and a goal that only wobbled counts as tipped.
    public static double TIP_SHIFT_IN = 6;

    // The tags were clearly in view before the shots and cannot be seen at all
    // afterwards:
    //   true  = count that as tipped (a goal lying on its side usually hides its tags)
    //   false = not sure, so fire the assurance shots
    // Set it to false if another robot often drives between the camera and the goal.
    public static boolean TIPPED_WHEN_TAGS_VANISH = true;

    // After the last ball is fed, wait this long (ms) for it to land and for the
    // goal to stop moving before looking
    public static double SETTLE_MS = 500;

    // Then look at this many camera pictures ...
    public static int CHECK_PICTURES = 6;

    // ... but never for longer than this (ms). If the camera is too slow or has
    // stopped, the robot gives up and fires the assurance shots.
    public static double CHECK_TIMEOUT_MS = 1000;
}
