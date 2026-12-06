package org.firstinspires.ftc.teamcode.config;

/**
 * DRIVER SETTINGS. How the gamepads behave in Tele Main.
 * Button layout itself lives in teleop/AllianceTeleOp.java.
 */
public class DriverConfig {

    // Which alliance's tags "Tele Main" follows: "BLUE" or "RED".
    // Change it here and rebuild when you switch sides.
    public static String MAIN_ALLIANCE = "BLUE";

    // Which alliance's tags the "Turret Tracking" TEST opmode follows: "BLUE" or "RED".
    public static String TEST_ALLIANCE = "BLUE";

    // How far a trigger must be pulled (0..1) before it counts as pressed
    public static double TRIGGER_THRESHOLD = 0.1;
}
