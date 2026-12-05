package org.firstinspires.ftc.teamcode.config;

/**
 * DRIVER SETTINGS. How the gamepads behave in Tele Main.
 * Button layout itself lives in teleop/AllianceTeleOp.java.
 */
public class DriverConfig {

    // true  = the turret starts in TRACKING and follows the tags on its own
    // false = the turret starts in MANUAL (bumpers); press Y to start tracking
    public static boolean TURRET_STARTS_IN_TRACKING = true;

    // Which alliance's tags "Tele Main" follows: "BLUE" or "RED".
    // Change it here and rebuild when you switch sides.
    public static String MAIN_ALLIANCE = "BLUE";

    // Which alliance's tags the "Turret Tracking" TEST opmode follows: "BLUE" or "RED".
    public static String TEST_ALLIANCE = "BLUE";

    // How far a trigger must be pulled (0..1) before it counts as pressed
    public static double TRIGGER_THRESHOLD = 0.1;
}
