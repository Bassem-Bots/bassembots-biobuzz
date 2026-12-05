package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * TURRET SETTINGS. Everything about the turret mechanism and how it tracks.
 *
 * Values marked "final" describe the robot as built; change them only if the robot
 * changes. The others are tuning values: change them live in FTC Dashboard
 * (192.168.43.1:8080/dash, Configuration tab, TurretConfig). Those changes are
 * lost on restart, so copy the numbers you settle on back into this file.
 */
@Config
public class TurretConfig {

    // Master switch. The turret no longer turns on the robot, so it is OFF: the turret
    // motor is not looked up in the robot configuration, nothing drives it, and
    // tracking and manual turning do nothing. All the turret code
    // is kept. To bring it back, set this to true and add the turret motor to the
    // robot configuration again (HardwareConfig.TURRET_MOTOR).
    public static final boolean ENABLED = false;

    // ---------------- MECHANICAL ----------------

    // 435 RPM Yellow Jacket = 383.6 ticks/rev (312 RPM = 537.7 | 223 RPM = 751.8)
    public static final double GOBILDA_MOTOR_TICKS = 383.6;
    // Turret ring gear and the pinion on the motor that drives it.
    // Confirmed against CAD and by the team, 2026-11-21.
    public static final int TURRET_GEAR_TEETH = 50;
    public static final int PINION_TEETH = 20;
    // Encoder ticks for one full turn of the turret
    public static final double TICKS_PER_TURRET_REV =
            GOBILDA_MOTOR_TICKS * TURRET_GEAR_TEETH / PINION_TEETH;
    public static final double TICKS_PER_DEGREE = TICKS_PER_TURRET_REV / 360.0;

    // Soft limits in degrees from the initialized center
    public static final double MAX_LIMIT_DEG = 180;
    public static final double MIN_LIMIT_DEG = -135;

    // Tracking aims this far inside the soft limits, leaving room for overshoot
    public static final double LIMIT_MARGIN_DEG = 5;

    // Only sets which way the MANUAL stick / bumpers turn the turret.
    // Do NOT flip this to fix tracking. Tracking and the soft limits need positive
    // motor power to increase the encoder angle; if it does not, fix the motor
    // direction or wiring.
    public static final double POWER_SIGN = -1.0;

    // ---------------- TRACKING ----------------

    // Fixed motor power used to turn toward the target while tracking (0..1)
    public static double TRACK_POWER = 0.3;
    // Inside this many degrees of the target the motor is switched off,
    // so the turret settles instead of buzzing
    public static double TOLERANCE_DEG = 0.5;
    // Most motor power the turret may use (0..1)
    public static double MAX_POWER = 0.8;
    // Aim offset in degrees, added to the target bearing (shoot left/right of tag center)
    public static double BEARING_OFFSET_DEG = 0.0;

    // Turret degrees, robot heading and tag bearing are all assumed positive
    // counter-clockwise seen from above.
    // Flip BEARING_SIGN if the turret drives AWAY from a tag while the robot is still.
    public static double BEARING_SIGN = 1.0;
    // Flip HEADING_SIGN if, with the tag covered, the turret turns WITH the robot
    // instead of staying pointed at the same spot in the room.
    public static double HEADING_SIGN = 1.0;

    // 0..1. How much of each new camera measurement is taken into the aim.
    // Lower = smoother but slower to follow the robot driving sideways past the tag.
    public static double AIM_FILTER_ALPHA = 0.5;

    // Turret power at full stick / bumper in MANUAL mode (0..1)
    public static double MANUAL_POWER_SCALE = 0.4;
}
