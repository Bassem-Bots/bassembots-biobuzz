package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * ROBOT AIM SETTINGS. Holding the shoot trigger turns the whole robot to face the
 * goal tags, and the transfer only starts once the robot is locked on.
 *
 * Tune these live in FTC Dashboard (192.168.43.1:8080/dash, Configuration tab,
 * RobotAimConfig). Those changes are lost on restart, so copy the numbers you
 * settle on back into this file.
 */
@Config
public class RobotAimConfig {

    // true  = shoot turns the robot to the goal and waits for the lock before feeding
    // false = shoot feeds straight away and the driver aims (the old behaviour).
    //         Use this if the camera or the Pinpoint dies mid-match.
    public static boolean ENABLED = true;

    // Which way the robot turns toward the target. Positive drive turn is clockwise.
    // Flip to 1.0 if the robot turns AWAY from the goal tags when you hold shoot.
    public static double TURN_SIGN = -1.0;

    // Turn power per degree of error, so 20 deg off = 20 * KP of turn power
    public static double KP = 0.02;
    // Smallest and largest turn power (0..1). The minimum has to be enough to move
    // the robot at all, or it stalls just short of the target.
    public static double MIN_TURN_POWER = 0.12;
    public static double MAX_TURN_POWER = 0.5;

    // Counts as lined up inside this many degrees. The turn stops here.
    public static double LOCK_TOLERANCE_DEG = 1.5;
    // The lock drops (and the transfer stops) if the robot is knocked further than this
    public static double UNLOCK_TOLERANCE_DEG = 4.0;
    // Must stay lined up this long before the lock counts, so a robot still swinging
    // past the target does not feed early
    public static double LOCK_DWELL_MS = 150;

    // To start a lock the goal tags must have been seen this recently
    public static double MAX_AIM_AGE_MS = 250;
    // Once locked, the robot trusts its Pinpoint heading and keeps the lock for this
    // long without seeing the tags (a ball or arm blocking the view for a moment)
    public static double LOCK_HOLD_MS = 1000;
}
