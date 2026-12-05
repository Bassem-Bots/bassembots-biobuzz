package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.DriverConfig;
import org.firstinspires.ftc.teamcode.helpers.TurretVision;
import org.firstinspires.ftc.vision.VisionPortal;

/**
 * Camera check. Moves NOTHING: it only shows what the turret camera sees, so you
 * can find out why the turret is not tracking.
 *
 * Point the camera at a goal tag and read the telemetry:
 *   "Camera" must say STREAMING.
 *   "Sees ..." lists every tag in the picture and whether it would be tracked,
 *   or why it is ignored. "Sees: no tags" means the picture is too dark, too
 *   blurry, the tag is too far or too small, or it is outside the camera's view.
 *
 * Gamepad 1 (changes are lost on restart; copy good values into CameraConfig):
 *   Y                   next camera mode (picture size / format), see MODES below
 *   Dpad up / down      exposure +/- 1 ms   (brighter / darker, more / less blur)
 *   Dpad right / left   gain +/- 16         (brighter / darker, more / less grain)
 *   A                   switch between AUTO exposure and manual. If tags appear in
 *                       AUTO but not in manual, the manual exposure is too dark.
 *   Bumpers             detection detail: right = see smaller / further tags (slower),
 *                       left = faster
 *   X                   save a snapshot of what the camera sees to the Control Hub
 *                       as /sdcard/FIRST/camera-check-N.jpg (N = mode number)
 *
 * Follows the alliance set in DriverConfig.TEST_ALLIANCE.
 */
@Disabled
@TeleOp(name = "Camera Check", group = "Linear Opmode")
public class CameraCheck extends LinearOpMode {

    /** One way of running the camera. Lens numbers are goBILDA's for each size. */
    private static final class Mode {
        final String name;
        final int width, height;
        final double f, cx, cy;
        final VisionPortal.StreamFormat format;

        Mode(String name, int width, int height, double f, double cx, double cy,
             VisionPortal.StreamFormat format) {
            this.name = name;
            this.width = width;
            this.height = height;
            this.f = f;
            this.cx = cx;
            this.cy = cy;
            this.format = format;
        }
    }

    private static final Mode[] MODES = {
            new Mode("1: 1280 x 800 MJPEG (full sensor)", 1280, 800,
                    908.758, 696.345, 376.979, VisionPortal.StreamFormat.MJPEG),
            new Mode("2: 640 x 480 MJPEG (fast)", 640, 480,
                    545.584, 350.588, 223.150, VisionPortal.StreamFormat.MJPEG),
            // (640 x 480 YUY2 was tried on the robot: this camera does not support it.)
            new Mode("3: 800 x 600 MJPEG", 800, 600,
                    684.509, 444.832, 283.680, VisionPortal.StreamFormat.MJPEG),
            new Mode("4: 1280 x 720 MJPEG", 1280, 720,
                    908.683, 706.785, 337.571, VisionPortal.StreamFormat.MJPEG),
    };

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLb, lastRb, lastA, lastX, lastY;

    @Override
    public void runOpMode() throws InterruptedException {

        int modeIndex = 0;
        TurretVision vision = open(MODES[modeIndex]);
        // Start at full detail (1): the best chance of finding small or distant tags.
        // Raise it with the left bumper to see how fast you can go and still see them.
        float decimation = 1f;
        vision.setDecimation(decimation);

        telemetry.addLine("Camera Check: nothing on the robot will move");
        telemetry.addLine("Checking " + DriverConfig.TEST_ALLIANCE + " tags");
        telemetry.addLine("Y = next camera mode");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                if (gamepad1.y && !lastY) {
                    telemetry.addLine("Switching camera mode...");
                    telemetry.update();
                    vision.close();
                    sleep(700);
                    modeIndex = (modeIndex + 1) % MODES.length;
                    vision = open(MODES[modeIndex]);
                    vision.setDecimation(decimation);
                }
                lastY = gamepad1.y;

                boolean ready = vision.configureCameraIfReady();
                vision.pollFresh();

                if (ready) {
                    if (gamepad1.dpad_up && !lastUp) {
                        vision.setExposureMs(vision.getExposureMs() + 1);
                    }
                    if (gamepad1.dpad_down && !lastDown) {
                        vision.setExposureMs(vision.getExposureMs() - 1);
                    }
                    if (gamepad1.dpad_right && !lastRight) {
                        vision.setGain(vision.getGain() + 16);
                    }
                    if (gamepad1.dpad_left && !lastLeft) {
                        vision.setGain(vision.getGain() - 16);
                    }
                    if (gamepad1.a && !lastA) {
                        vision.setAutoExposure(!vision.isAutoExposure());
                    }
                }
                if (gamepad1.x && !lastX) {
                    vision.saveSnapshot("camera-check-" + (modeIndex + 1));
                }
                if (gamepad1.right_bumper && !lastRb) {
                    decimation = Math.max(1f, decimation - 1f);
                    vision.setDecimation(decimation);
                }
                if (gamepad1.left_bumper && !lastLb) {
                    decimation = Math.min(4f, decimation + 1f);
                    vision.setDecimation(decimation);
                }

                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;
                lastLeft = gamepad1.dpad_left;
                lastRight = gamepad1.dpad_right;
                lastLb = gamepad1.left_bumper;
                lastRb = gamepad1.right_bumper;
                lastA = gamepad1.a;
                lastX = gamepad1.x;

                telemetry.addData("Mode (Y = next)", MODES[modeIndex].name);
                vision.addTelemetry(telemetry);
                telemetry.addData("Decimation (bumpers)", "%.0f", decimation);
                telemetry.addLine("Dpad up/down = exposure, left/right = gain");
                telemetry.addLine("A = auto / manual exposure, X = save snapshot");
                telemetry.update();

                // Nothing here needs to run fast. Leave the processor to the camera.
                sleep(20);
            }
        } finally {
            vision.close();
        }
    }

    private TurretVision open(Mode mode) {
        return new TurretVision(hardwareMap, DriverConfig.TEST_ALLIANCE,
                mode.width, mode.height, mode.f, mode.f, mode.cx, mode.cy, mode.format);
    }
}
