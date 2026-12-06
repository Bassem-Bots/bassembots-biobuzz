package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * GOAL AND ROBOT POSITIONS ON THE FIELD, for working out the shooting distance from
 * the Pinpoint odometry instead of the camera.
 *
 * All positions are in inches on the same field grid the autonomous opmodes use
 * (Pedro: 0..144 on both sides, heading 0 = facing +x, counter-clockwise positive).
 *
 * The distance the shooter table is built from changes with this switch: after
 * turning USE_ODOMETRY_RANGE on or off, redo the calibration points in ShooterConfig.
 *
 * Tune these live in FTC Dashboard (192.168.43.1:8080/dash, Configuration tab,
 * GoalPoseConfig). Those changes are lost on restart, so copy the numbers you settle
 * on back into this file.
 */
@Config
public class GoalPoseConfig {

    // true  = shooting distance is measured from the robot's field position to the goal
    //         below, so it works even when no tag is in view. Falls back to the camera
    //         distance if the Pinpoint is missing or not ready.
    // false = shooting distance is the camera's distance to the goal tags
    public static boolean USE_ODOMETRY_RANGE = true;

    // Where the goal is, aimed at its opening. PLACEHOLDER VALUES, NOT MEASURED:
    // check them against the field drawing or by driving the robot up to the goal and
    // reading x / y off the Driver Station.
    public static double RED_GOAL_X_IN = 138;
    public static double RED_GOAL_Y_IN = 138;
    public static double BLUE_GOAL_X_IN = 6;
    public static double BLUE_GOAL_Y_IN = 138;

    // true  = at the start of TeleOp, tell the Pinpoint the robot is at the start pose
    //         below. Put the robot there before pressing INIT.
    // false = keep the position the Pinpoint already has (it keeps it between opmodes,
    //         so this carries on from where autonomous ended, if the robot was not moved
    //         and the robot was not power-cycled).
    public static boolean APPLY_TELEOP_START_POSE = true;
    // PLACEHOLDER VALUES: where the robot is placed for TeleOp, heading in degrees
    public static double RED_START_X_IN = 56;
    public static double RED_START_Y_IN = 8;
    public static double RED_START_HEADING_DEG = 270;
    public static double BLUE_START_X_IN = 88;
    public static double BLUE_START_Y_IN = 8;
    public static double BLUE_START_HEADING_DEG = 270;

    public static double goalX(String alliance) {
        return isRed(alliance) ? RED_GOAL_X_IN : BLUE_GOAL_X_IN;
    }

    public static double goalY(String alliance) {
        return isRed(alliance) ? RED_GOAL_Y_IN : BLUE_GOAL_Y_IN;
    }

    public static double startX(String alliance) {
        return isRed(alliance) ? RED_START_X_IN : BLUE_START_X_IN;
    }

    public static double startY(String alliance) {
        return isRed(alliance) ? RED_START_Y_IN : BLUE_START_Y_IN;
    }

    public static double startHeadingDeg(String alliance) {
        return isRed(alliance) ? RED_START_HEADING_DEG : BLUE_START_HEADING_DEG;
    }

    private static boolean isRed(String alliance) {
        return alliance.equalsIgnoreCase("RED");
    }
}
