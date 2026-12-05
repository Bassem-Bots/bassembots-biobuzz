package org.firstinspires.ftc.teamcode.config;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

/**
 * HARDWARE NAMES AND DIRECTIONS.
 *
 * Each name must match the robot configuration on the Driver Station exactly.
 * If a mechanism runs backwards, flip its direction here.
 * (The camera name is in CameraConfig. The autonomous drive setup is separate, in
 * utils/pedro/Constants.java, and must be kept in step with the drive names here.)
 */
public class HardwareConfig {

    // ---------------- DRIVE MOTORS ----------------
    public static final String LEFT_FRONT = "left_front";
    public static final String RIGHT_FRONT = "right_front";
    public static final String LEFT_BACK = "left_back";
    public static final String RIGHT_BACK = "right_back";

    public static final Direction LEFT_FRONT_DIRECTION = Direction.REVERSE;
    public static final Direction LEFT_BACK_DIRECTION = Direction.REVERSE;
    public static final Direction RIGHT_FRONT_DIRECTION = Direction.FORWARD;
    public static final Direction RIGHT_BACK_DIRECTION = Direction.FORWARD;

    // ---------------- MECHANISM MOTORS ----------------
    public static final String SHOOTER_MOTOR = "left_shooter";
    public static final Direction SHOOTER_DIRECTION = Direction.REVERSE;
    // Second flywheel motor, on the other side of the same wheel. It needs its own
    // encoder cable. If it fights the first motor (or spins the wrong way), flip
    // its direction.
    public static final String SHOOTER_MOTOR_2 = "right_shooter";
    public static final Direction SHOOTER_2_DIRECTION = Direction.REVERSE;
    // Turret motor. Only used when TurretConfig.ENABLED is true. Its encoder cable
    // must be plugged into the same port.
    public static final String TURRET_MOTOR = "shooter_turn_motor";
    public static final String INTAKE_MOTOR = "intake_motor";
    public static final String TRANSFER_MOTOR = "transfer_motor";

    // ---------------- SERVOS ----------------
    public static final String LEFT_INTAKE_SERVO = "left_intake";
    public static final String RIGHT_INTAKE_SERVO = "right_intake";
    // Kicker: a normal (position) servo. If this name is not in the robot
    // configuration the robot still runs, and the screen says KICKER NOT FOUND.
    public static final String KICKER_SERVO = "kicker";

    // ---------------- SENSORS ----------------
    // goBILDA Pinpoint odometry computer (used for turret tracking and autonomous)
    public static final String PINPOINT = "pinpoint";
}
