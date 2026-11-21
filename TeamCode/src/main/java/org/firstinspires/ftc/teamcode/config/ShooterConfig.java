package org.firstinspires.ftc.teamcode.config;

/**
 * SHOOTER, INTAKE AND TRANSFER SETTINGS.
 *
 * Intake and transfer powers are 0..1; make one negative if that mechanism runs the
 * wrong way. Flywheel speeds are in rpm.
 */
public class ShooterConfig {

    // ================= FLYWHEEL SPEED =================
    // All speeds are MOTOR rpm (the flywheel itself turns 3 times faster).
    // The hub holds the speed you ask for, so a low battery gives the same shot
    // as a full one, as long as the motor can still reach that speed.

    // The flywheel motor as built: goBILDA 6000 RPM, no gearbox
    public static final double SHOOTER_TICKS_PER_REV = 28.0;
    public static final double SHOOTER_FREE_RPM = 6000.0;

    // Speed used when the distance table below is switched off, or before any
    // goal tag has been seen
    public static double DEFAULT_SHOOT_RPM = 4000;
    // How much one dpad press changes the speed in TeleOp
    public static double RPM_STEP = 100;
    // The speed is never set outside these. The motor cannot hold a speed close
    // to its free speed, so keep the top below about 90% of 6000.
    public static double MIN_SHOOT_RPM = 1000;
    public static double MAX_SHOOT_RPM = 5400;

    // How fast the target speed rises when the flywheel is switched on.
    // Lower = gentler on the battery but slower to be ready (4000 rpm at 8000
    // per second takes half a second). Lower this if the battery still dips.
    public static double SPINUP_RPM_PER_SEC = 8000;

    // The feeder is allowed to run only when the measured speed is within this
    // many rpm of the target...
    public static double READY_TOLERANCE_RPM = 100;
    // ...and has stayed there for this long (seconds)
    public static double READY_HOLD_SEC = 0.10;

    // If the flywheel is told to spin but no speed is measured for this long
    // (seconds), the encoder cable is out, in the wrong port or backwards. The
    // flywheel then carries on WITHOUT speed control (see below) so you can still shoot.
    public static double NO_READING_SEC = 1.0;

    // ---- Running without speed control (only used if no speed can be measured) ----
    // Power is set from the target speed and raised as the battery sags, treating
    // this voltage as "normal". Shots are less consistent than with the encoder.
    public static double NOMINAL_BATTERY_VOLTS = 12.0;
    // With no speed to measure, the feeder opens this long (seconds) after the
    // flywheel reaches full command. It cannot tell when a ball has slowed the wheel.
    public static double OPEN_LOOP_READY_SEC = 0.8;

    // Speed control gains. Tune in the "Shooter Tuner" opmode.
    //   kF: the main term. Measured speed sits BELOW target -> raise it.
    //       Starting value is 32767 / (6000 rpm in encoder counts per second = 2800).
    //   kP: how hard it pushes back after a ball slows the wheel.
    //       Slow to recover -> raise it. Speed hunts up and down -> lower it.
    public static double SHOOTER_KF = 11.7;
    public static double SHOOTER_KP = 1.2;
    public static double SHOOTER_KI = 0.12;
    public static double SHOOTER_KD = 0.0;

    // ================= SPEED FROM DISTANCE =================
    // false = always use DEFAULT_SHOOT_RPM (plus the driver's dpad trim)
    // true  = pick the speed from the table below using the distance to the goal tags
    public static boolean USE_RANGE_FOR_SPEED = false;
    // Distance to the goal tags in inches ("Range to goal" on the Driver Station),
    // nearest first, and the motor rpm that scores from each distance.
    // PLACEHOLDER VALUES, NOT CALIBRATED: measure your own before switching this on.
    public static double[] RANGE_TABLE_IN = {40, 80, 120};
    public static double[] RANGE_TABLE_RPM = {3200, 3800, 4400};

    // ================= INTAKE AND TRANSFER =================
    // false = the transfer only runs when feeding a shot, so balls wait at the intake
    // true  = the transfer also runs while the intake trigger is held
    public static boolean TRANSFER_RUNS_WHILE_INTAKING = false;

    // Intake motor and the two intake servos
    public static double INTAKE_POWER = 1.0;
    // Transfer motor (moves balls from the intake up to the shooter)
    public static double TRANSFER_POWER = 1.0;
}
