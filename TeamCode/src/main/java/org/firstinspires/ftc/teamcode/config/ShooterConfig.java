package org.firstinspires.ftc.teamcode.config;

import com.acmerobotics.dashboard.config.Config;

/**
 * SHOOTER, INTAKE AND TRANSFER SETTINGS.
 *
 * Intake and transfer powers are 0..1; make one negative if that mechanism runs the
 * wrong way. Flywheel speeds are in rpm.
 *
 * The non-final values can be changed live in FTC Dashboard (192.168.43.1:8080/dash,
 * Configuration tab, ShooterConfig). Those changes are lost on restart, so copy the
 * numbers you settle on back into this file.
 */
@Config
public class ShooterConfig {

    // ================= FLYWHEEL SPEED =================
    // All speeds are MOTOR rpm. The belt gears the flywheel UP 2:1, so the wheel turns
    // twice as fast as the motor: 2500 motor rpm = 5000 wheel rpm.
    // That gearing makes the wheel hard to turn. Asking for too much speed overloads
    // the motor: slow to spin up, hot, and the battery sags. Use the lowest speed
    // that scores. (A 1:1 belt was tried on 2026-11-21; its top wheel speed of about
    // 6000 rpm was not enough.)
    // The hub holds the speed you ask for (velocity PIDF, below), so a low battery
    // gives the same shot as a full one, as long as the motor can still reach that speed.

    // The flywheel motor as built: goBILDA 6000 RPM, no gearbox
    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_FREE_RPM = 6000.0;
    // Flywheel turns per motor turn (belt geared up 2:1). Only used to show the wheel
    // speed. Change it if the pulleys change.
    public static final double FLYWHEEL_GEAR_UP = 2.0;

    // The speed the flywheel starts at when you press B (and the speed used when the
    // distance table below is switched off). The dpad then moves it up and down.
    // Copied from biobuzz-2027 (1190 ticks/sec).
    public static double DEFAULT_SHOOT_RPM = 2400;
    // How much one dpad press changes the speed in TeleOpx
    public static double RPM_STEP = 100;
    // The speed is never set outside these. The motor's free speed is 6000 on a full
    // battery, and less on a low one. If the flywheel shows "Below target" at the
    // top, the motor has no more to give: that speed is out of reach.
    public static double MIN_SHOOT_RPM = 500;
    public static double MAX_SHOOT_RPM = 6000;

    // Presets, picked with dpad left / right in TeleOp (left = previous, right = next).
    // Each preset is a shooter angle in degrees and the motor rpm that goes with it.
    // The first preset is selected at start. Picking a preset clears the dpad up/down
    // trim. The distance table below, when switched on, overrides these.
    public static double[] PRESET_ANGLES_DEG = {0, 15, 55};
    public static double[] PRESET_RPMS = {2500, 2550, 2700};

    // The flywheel shows READY on screen when the measured speed is within this
    // many rpm of the target. (Display only: the feeder does NOT wait for it.)
    public static double READY_TOLERANCE_RPM = 60;

    // Soft start. When the flywheel is switched on, the speed asked for climbs to the
    // target at this many motor rpm per second, instead of jumping there at once
    // (the jump is full power from a standstill, which shocks the belt).
    // 2500 = about 1 second to reach 2500 rpm. Lower = gentler on the belt but
    // slower to reach speed. 0 = no ramp (the old behaviour).
    // The feeder does not wait for the ramp, so for a full-speed first shot start
    // the flywheel with B before shooting.
    public static double SPINUP_RPM_PER_SEC = 2500;

    // ---- Speed control (velocity PIDF, run by the motor hub, in encoder ticks/sec) ----
    // Both flywheel motors use these. Tune them in the "Shooter Tuner" opmode.
    // Copied from biobuzz-2027, tuned there with one 6000 rpm motor. Here two of the
    // same motors share the wheel, so check them in the tuner and adjust if needed.
    // (kF is roughly 32767 / the top speed in ticks/sec, 11.7 for a 6000 rpm motor.)
    //   kF: the main term. Measured speed sits BELOW target -> raise it.
    //   kP: how hard it pushes when the speed is off target.
    //   kI, kD: leave at 0 unless kF and kP are not enough.
    public static double kP = 51.5;
    public static double kI = 0;
    public static double kD = 0;
    public static double kF = 13.3;

    // ================= SPEED FROM DISTANCE =================
    // false = always use DEFAULT_SHOOT_RPM (plus the driver's dpad trim)
    // true  = pick the speed from the table below using the distance to the goal tags
    public static boolean USE_RANGE_FOR_SPEED = false;
    // Distance to the goal tags in inches ("Range to goal" on the Driver Station),
    // nearest first, and the motor rpm that scores from each distance.
    // true  = fit one straight line through the table points (linear regression:
    //         rpm = slope * distance + intercept), so noisy measurements average out.
    //         Add as many rows as you like, the more shots you log the better the fit.
    // false = draw straight lines between neighbouring rows instead
    public static boolean USE_LINEAR_FIT = true;
    // PLACEHOLDER VALUES, NOT CALIBRATED: measure your own before switching this on.
    // To calibrate: stand at several distances, tune the rpm (dpad) until it scores,
    // and add a row to both arrays (same order, same length).
    public static double[] RANGE_TABLE_IN = {40, 80, 120};
    public static double[] RANGE_TABLE_RPM = {2200, 2500, 2800};

    // ================= KICKER =================
    // Servo positions, 0..1. Button A on gamepad 1 switches between the two.
    // The servo is not moved at all until A is pressed for the first time.
    // Change these in small steps: a position the kicker cannot reach makes the
    // servo strain and get hot.
    public static double KICKER_OFF_POS = 0.0;
    public static double KICKER_ENGAGED_POS = 0.5;

    // ================= INTAKE AND TRANSFER =================
    // false = the transfer only runs while the shoot trigger is held, so balls wait at the intake
    // true  = the transfer also runs while the intake trigger is held
    public static boolean TRANSFER_RUNS_WHILE_INTAKING = false;

    // Intake motor and the two intake servos
    public static double INTAKE_POWER = 1.0;
    // Transfer motor (moves balls from the intake up to the shooter)
    public static double TRANSFER_POWER = 1.0;
}
