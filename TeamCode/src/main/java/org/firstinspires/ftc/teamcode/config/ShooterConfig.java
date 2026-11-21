package org.firstinspires.ftc.teamcode.config;

/**
 * SHOOTER, INTAKE AND TRANSFER SETTINGS.
 *
 * Intake and transfer powers are 0..1; make one negative if that mechanism runs the
 * wrong way. Flywheel speeds are in rpm.
 */
public class ShooterConfig {

    // ================= FLYWHEEL SPEED =================
    // All speeds are MOTOR rpm. The belt gears the flywheel UP 3:1, so the wheel turns
    // three times faster than the motor: 2500 motor rpm = 7500 wheel rpm.
    // That gearing makes the wheel hard to turn. Asking for too much speed overloads
    // the motor: slow to spin up, hot, and the battery sags. Use the lowest speed
    // that scores. (A 1:1 belt was tried on 2026-11-21; its top wheel speed of about
    // 6000 rpm was not enough.)
    // The hub holds the speed you ask for, so a low battery gives the same shot
    // as a full one, as long as the motor can still reach that speed.

    // The flywheel motor as built: goBILDA 6000 RPM, no gearbox
    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_FREE_RPM = 6000.0;
    // Flywheel turns per motor turn (60-tooth pulley on the motor driving a 20-tooth
    // pulley on the wheel = 3). Only used to show the wheel speed. Change it if the
    // pulleys change.
    public static final double FLYWHEEL_GEAR_UP = 3.0;

    // The speed the flywheel starts at when you press B (and the speed used when the
    // distance table below is switched off). The dpad then moves it up and down.
    // 2500 motor rpm = 7500 wheel rpm, which is 25% more than the 1:1 belt could reach.
    public static double DEFAULT_SHOOT_RPM = 2500;
    // How much one dpad press changes the speed in TeleOp
    public static double RPM_STEP = 100;
    // The speed is never set outside these. The motor's free speed is 6000 on a full
    // battery, and less on a low one. If the flywheel shows "Below target" at the
    // top, the motor has no more to give: that speed is out of reach.
    public static double MIN_SHOOT_RPM = 500;
    public static double MAX_SHOOT_RPM = 4000;

    // How fast the target speed rises when the flywheel is switched on.
    // Lower = gentler on the battery and motor but slower to be ready (2500 rpm
    // at 2500 per second takes one second, plus however long the heavy wheel takes
    // to catch up). Lower this if the battery dips.
    public static double SPINUP_RPM_PER_SEC = 2500;

    // The flywheel shows READY on screen when the measured speed is within this
    // many rpm of the target... (Display only: the feeder does NOT wait for it.)
    public static double READY_TOLERANCE_RPM = 60;
    // ...and has stayed there for this long (seconds)
    public static double READY_HOLD_SEC = 0.10;

    // If the flywheel is told to spin and its encoder has not counted forward at
    // all after this long (seconds), the encoder cable is out, in the wrong port or
    // backwards. The flywheel then carries on WITHOUT speed control (see below) so
    // you can still shoot. A wheel that is merely slow to start does not trip this.
    public static double NO_READING_SEC = 2.0;

    // ---- Running without speed control (only used if no speed can be measured) ----
    // Power is set from the target speed and raised as the battery sags, treating
    // this voltage as "normal". Shots are less consistent than with the encoder.
    public static double NOMINAL_BATTERY_VOLTS = 12.0;
    // Never more than this much power without speed control (0..1). A hot motor or
    // a battery dropping under 10 V means this is too high.
    public static double OPEN_LOOP_MAX_POWER = 1.0;
    // With no speed to measure, the flywheel shows READY this long (seconds) after
    // it reaches full command. Display only.
    public static double OPEN_LOOP_READY_SEC = 0.8;

    // ================= MOTOR PROTECTION =================
    // There is no temperature sensor, so the code watches the motor's CURRENT, which
    // is what heats it. Three separate limits, each switches the flywheel off:

    // 1. Overload: more than MAX_FLYWHEEL_AMPS for longer than OVERLOAD_SEC.
    //    (A short surge while spinning up is normal and allowed.)
    public static double MAX_FLYWHEEL_AMPS = 8.5;
    public static double OVERLOAD_SEC = 6.0;

    // 2. Jam: told to spin, not turning after NO_READING_SEC, and drawing at least
    //    this many amps. A jammed motor heats up fastest of all.
    public static double STALL_AMPS = 6.0;

    // 3. Heat budget: an estimate of heat built up over time. Current above
    //    CONTINUOUS_AMPS adds heat (faster the higher it is), current below it lets
    //    the motor cool. At HEAT_LIMIT the flywheel stops and will not restart until
    //    it has cooled to half. Roughly: 8 A trips in 20 s, 6 A in 50 s, 5 A in 2 minutes.
    //    Lower HEAT_LIMIT or CONTINUOUS_AMPS if the motor still gets too hot to touch.
    //    (Eased on 2026-11-21 at the team's request; the first values were 3.0 and 400.)
    public static double CONTINUOUS_AMPS = 4.0;
    public static double HEAT_LIMIT = 1000;

    // false switches all three off. Only for diagnosing a false stop.
    public static boolean MOTOR_PROTECTION = true;

    // Speed control gains. Tune in the "Shooter Tuner" opmode.
    //   kF: the main term. Measured speed sits BELOW target -> raise it.
    //       Starting value is 32767 / (6000 rpm in encoder counts per second = 2800).
    //   kP: how hard it pushes when the speed is off target: at start, and after
    //       a ball slows the wheel. Slow to get going or to recover -> raise it.
    //       Speed hunts up and down -> lower it.
    //   kI: mops up a small leftover error. Set to 0 while tuning kF and kP,
    //       then to about one tenth of kP.
    public static double SHOOTER_KF = 11.7;
    public static double SHOOTER_KP = 10.0;
    public static double SHOOTER_KI = 0;
    public static double SHOOTER_KD = 0.0;

    // ================= SPEED FROM DISTANCE =================
    // false = always use DEFAULT_SHOOT_RPM (plus the driver's dpad trim)
    // true  = pick the speed from the table below using the distance to the goal tags
    public static boolean USE_RANGE_FOR_SPEED = false;
    // Distance to the goal tags in inches ("Range to goal" on the Driver Station),
    // nearest first, and the motor rpm that scores from each distance.
    // PLACEHOLDER VALUES, NOT CALIBRATED: measure your own before switching this on.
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
    public static boolean TRANSFER_RUNS_WHILE_INTAKING = true;

    // Intake motor and the two intake servos
    public static double INTAKE_POWER = 1.0;
    // Transfer motor (moves balls from the intake up to the shooter)
    public static double TRANSFER_POWER = 1.0;
}
