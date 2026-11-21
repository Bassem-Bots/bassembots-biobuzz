package org.firstinspires.ftc.teamcode.helpers;

public class TurretConstants {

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

    // Used only when a camera frame's timestamp is unusable: assumed delay between
    // a frame being captured and its detection reaching the loop.
    public static double CAMERA_LATENCY_FALLBACK_SEC = 0.06;
    // 0..1. How much of each new camera measurement is taken into the aim.
    // Lower = smoother but slower to follow the robot driving sideways past the tag.
    public static double AIM_FILTER_ALPHA = 0.5;

    public static double MAX_TRACK_POWER = 0.8;
    public static double MANUAL_POWER_SCALE = 0.4;

    // ---------------- GOBILDA GLOBAL SHUTTER CAMERA (3122-0004-0001) ----------------
    // OV9782, USB VID 0xC45 / PID 0x366, calibrated by goBILDA at each resolution.
    // If you change the resolution, change the intrinsics to match:
    //   1280x800: 908.758, 908.758, 696.345, 376.979
    //   1280x720: 908.683, 908.683, 706.785, 337.571
    //    800x600: 684.509, 684.509, 444.832, 283.680
    //    640x480: 545.584, 545.584, 350.588, 223.150
    //    320x240: 270.260, 270.260, 173.207, 120.382
    public static final String CAMERA_NAME = "Webcam 1";
    public static final int CAMERA_WIDTH = 640;
    public static final int CAMERA_HEIGHT = 480;

    public static final double CAMERA_FX = 545.584;
    public static final double CAMERA_FY = 545.584;
    public static final double CAMERA_CX = 350.588;
    public static final double CAMERA_CY = 223.150;

    // Short manual exposure so the tag is not smeared while the robot moves.
    // Raise one step at a time (max about 5) if the image is too dark to detect.
    public static long CAMERA_EXPOSURE_MS = 2;
    // Clipped to what the camera supports. High gain makes up for the short exposure.
    public static int CAMERA_GAIN = 255;
    // Higher = faster detection but shorter range
    public static float APRILTAG_DECIMATION = 3f;
}
