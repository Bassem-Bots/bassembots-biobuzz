package org.firstinspires.ftc.teamcode.config;

/**
 * TURRET SETTINGS. Everything about the turret mechanism and how it tracks.
 *
 * Values marked "final" describe the robot as built; change them only if the robot
 * changes. The others are tuning values: the Turret Tuner and Turret Tracking
 * opmodes change them live from the gamepad, but those changes are lost on
 * restart, so copy the numbers you settle on back into this file.
 */
public class TurretConfig {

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

    // Tracking stops this far inside the soft limits, leaving room for overshoot
    public static final double LIMIT_MARGIN_DEG = 5;

    // Only sets which way the MANUAL stick / bumpers turn the turret.
    // Do NOT flip this to fix tracking. Tracking and the soft limits need positive
    // motor power to increase the encoder angle; if it does not, fix the motor
    // direction or wiring (see the Turret Tuner opmode).
    public static final double POWER_SIGN = -1.0;

    // ---------------- TRACKING TUNING ----------------
    // Tune kP, kD, kS in the "Turret Tuner" opmode, then kV in "Turret Tracking".


    // Main gain: motor power per degree of error. Too low = slow, too high = overshoot.
    public static double kP = 0.02;
    // Damping. Acts on turret speed measured by the motor encoder.
    public static double kD = 0.001;
    // Feedforward: power per (degree/second) of turret speed needed to cancel robot
    // rotation. Starting value is 1 / free speed (435 RPM / 2.5 = 174 RPM = 1044 deg/s).
    // If the turret lags when the robot spins raise it; if it leads, lower it.
    public static double kV = 0.00096;
    // Minimum power to overcome static friction, added in the direction of the error.
    public static double kS = 0.07;

    // Inside this many degrees of the target the kS push is dropped (plain P only),
    // so the turret settles instead of buzzing
    public static double ANGLE_TOLERANCE_DEG = 0.5;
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

    // Most motor power tracking may use (0..1)
    public static double MAX_TRACK_POWER = 0.8;
    // Turret power at full stick / bumper in MANUAL mode (0..1)
    public static double MANUAL_POWER_SCALE = 0.4;
}
