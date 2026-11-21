package org.firstinspires.ftc.teamcode.config;

/**
 * SHOOTER, INTAKE AND TRANSFER SETTINGS.
 *
 * All powers are 0..1. Make a power negative if that mechanism runs the wrong way.
 */
public class ShooterConfig {

    // Flywheel power when the opmode starts
    public static double SHOOTER_POWER = 0.85;
    // How much one dpad press changes the flywheel power in TeleOp
    public static double SHOOTER_POWER_STEP = 0.05;
    // Dpad down cannot take the flywheel power below this
    public static double MIN_SHOOTER_POWER = 0.1;

    // The flywheel has no encoder, so the robot waits this long for it to reach
    // speed before feeding a ball. Raise it if the first shot falls short.
    public static double SPINUP_SECONDS = 0.8;

    // Intake motor and the two intake servos
    public static double INTAKE_POWER = 1.0;
    // Transfer motor (moves balls from the intake up to the shooter)
    public static double TRANSFER_POWER = 1.0;
}
