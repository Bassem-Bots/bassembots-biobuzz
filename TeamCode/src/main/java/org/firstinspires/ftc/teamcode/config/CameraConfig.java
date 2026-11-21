package org.firstinspires.ftc.teamcode.config;

/**
 * CAMERA SETTINGS. The turret camera and how AprilTags are detected with it.
 */
public class CameraConfig {

    // ---------------- HOW THE CAMERA IS MOUNTED ----------------

    // How far the camera is tilted UP from level, in degrees.
    //   0 = looking straight ahead, 45 = looking up at 45 degrees, negative = down.
    // The camera must face the same way the balls leave the shooter and must not
    // be rolled onto its side. Change this if you re-angle the camera bracket:
    // a wrong value does not stop tracking, but the turret over- or under-corrects
    // on its way to the tag.
    public static double CAMERA_PITCH_DEG = 45.0;

    // ---------------- GOBILDA GLOBAL SHUTTER CAMERA (3122-0004-0001) ----------------
    // OV9782, USB VID 0xC45 / PID 0x366, calibrated by goBILDA at each resolution.
    // If you change the resolution, change the intrinsics to match:
    //   1280x800: 908.758, 908.758, 696.345, 376.979
    //   1280x720: 908.683, 908.683, 706.785, 337.571
    //    800x600: 684.509, 684.509, 444.832, 283.680
    //    640x480: 545.584, 545.584, 350.588, 223.150
    //    320x240: 270.260, 270.260, 173.207, 120.382
    // Name of the camera in the robot configuration on the Driver Station
    public static final String CAMERA_NAME = "Webcam 1";
    // Full sensor resolution: widest view (about 70 degrees side to side).
    // A smaller size detects faster but sees less; if you change it, change the
    // four lens numbers below to the matching row of the table above.
    public static final int CAMERA_WIDTH = 1280;
    public static final int CAMERA_HEIGHT = 800;

    public static final double CAMERA_FX = 908.758;
    public static final double CAMERA_FY = 908.758;
    public static final double CAMERA_CX = 696.345;
    public static final double CAMERA_CY = 376.979;

    // Short manual exposure so the tag is not smeared while the robot moves.
    // Raise one step at a time (max about 5) if the image is too dark to detect.
    public static long CAMERA_EXPOSURE_MS = 2;
    // Clipped to what the camera supports. High gain makes up for the short exposure.
    public static int CAMERA_GAIN = 255;
    // Higher = faster detection but shorter range. At 1280x800 the detector has
    // four times the pixels of 640x480: if "Vision FPS" on the Driver Station is
    // low, raise this before lowering the resolution.
    public static float APRILTAG_DECIMATION = 3f;

    // Used only when a camera frame's timestamp is unusable: assumed delay between
    // a frame being captured and its detection reaching the loop.
    public static double CAMERA_LATENCY_FALLBACK_SEC = 0.06;
}
