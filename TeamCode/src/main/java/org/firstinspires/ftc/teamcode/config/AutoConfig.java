package org.firstinspires.ftc.teamcode.config;

/**
 * AUTONOMOUS SETTINGS for the "Tracking Auto" opmodes (auto/TrackingAuto.java).
 * The path itself (the points the robot drives to) is in that file.
 */
public class AutoConfig {

    // ---- Only used by the "Shoot" versions ----

    // At the shooting spot the robot waits up to this long (seconds) for the camera
    // to find the goal tags before it shoots anyway
    public static double AIM_WAIT_SEC = 1.5;

    // How long it then stays and shoots (seconds). The intake and transfer run the
    // whole time, without waiting for the flywheel. Raise it if a ball is left in
    // the robot.
    public static double SHOOT_SEC = 4.0;
}
