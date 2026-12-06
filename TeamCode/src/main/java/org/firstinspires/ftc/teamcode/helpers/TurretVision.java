package org.firstinspires.ftc.teamcode.helpers;

import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.config.CameraConfig;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Turret camera: finds the goal AprilTag cluster for one alliance.
 *
 * BioBuzz goal tags come in groups of four called clusters:
 *   RED SCORING  = tag IDs 30-33      RED AUDIENCE  = tag IDs 34-37
 *   BLUE AUDIENCE = tag IDs 38-41     BLUE SCORING  = tag IDs 42-45
 * Seeing any one tag of a group is enough to get that cluster.
 *
 * The camera runs with a short manual exposure so the tag stays sharp while the
 * robot is moving, and only detections from a new frame are ever returned.
 */
public class TurretVision {

    private static final String SNAPSHOT_FOLDER = "/sdcard/FIRST/";
    private static final int MAX_CONFIGURE_ATTEMPTS = 20;
    private static final long SETTLE_NANOS = 750_000_000L;
    private static final long STEP_GAP_NANOS = 150_000_000L;
    private static final long NO_FRAMES_NANOS = 1_000_000_000L;

    private long streamingSinceNanos = 0;
    private long lastStepNanos = 0;
    private long lastFrameNanos = 0;
    private boolean firstPoll = true;

    private final String alliancePrefix;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;
    private final BrightnessProbe brightnessProbe = new BrightnessProbe();

    private boolean cameraConfigured = false;
    private int configureAttempts = 0;
    private String exposureStatus = "not set yet (camera starting)";

    // What the newest frame showed, one line per tag group, for telemetry
    private final List<String> seen = new ArrayList<>();
    private long framesWithAnyTag = 0;
    private long frames = 0;

    /**
     * @param alliancePrefix "RED" or "BLUE"
     */
    public TurretVision(HardwareMap hardwareMap, String alliancePrefix) {
        this(hardwareMap, alliancePrefix,
                CameraConfig.CAMERA_WIDTH, CameraConfig.CAMERA_HEIGHT,
                CameraConfig.CAMERA_FX, CameraConfig.CAMERA_FY,
                CameraConfig.CAMERA_CX, CameraConfig.CAMERA_CY,
                VisionPortal.StreamFormat.MJPEG);
    }

    /**
     * Same, but with the picture size, lens numbers and stream format given
     * directly. Used by the Camera Check opmode to try different camera modes.
     */
    public TurretVision(HardwareMap hardwareMap, String alliancePrefix,
                        int width, int height,
                        double fx, double fy, double cx, double cy,
                        VisionPortal.StreamFormat format) {
        this.alliancePrefix = alliancePrefix.toUpperCase();

        // goBILDA Global Shutter USB Camera (3122-0004-0001)
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(fx, fy, cx, cy)
                .build();
        aprilTag.setDecimation(CameraConfig.APRILTAG_DECIMATION);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CameraConfig.CAMERA_NAME))
                .setCameraResolution(new Size(width, height))
                .setStreamFormat(format)
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .addProcessor(brightnessProbe)
                .build();
    }

    /**
     * Applies manual exposure and gain. The camera only accepts these once it is
     * streaming, and needs a moment between switching to manual and taking the
     * exposure value, so this does one step per call. Call it every loop.
     *
     * @return true once it has finished (check getExposureStatus() for the result)
     */
    public boolean configureCameraIfReady() {
        if (cameraConfigured) {
            return true;
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            streamingSinceNanos = 0;
            return false;
        }

        // Camera settings are slow USB commands. Sending them the instant the stream
        // starts, or many in a row, can stall the camera, so wait for the stream to
        // settle and leave a gap between steps.
        long now = System.nanoTime();
        if (streamingSinceNanos == 0) {
            streamingSinceNanos = now;
        }
        if (now - streamingSinceNanos < SETTLE_NANOS || now - lastStepNanos < STEP_GAP_NANOS) {
            return false;
        }
        lastStepNanos = now;

        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        if (exposure == null
                || !exposure.isExposureSupported()
                || !exposure.isModeSupported(ExposureControl.Mode.Manual)) {
            exposureStatus = "AUTO (camera has no manual exposure) - expect blur when moving";
            cameraConfigured = true;
            return true;
        }

        if (++configureAttempts > MAX_CONFIGURE_ATTEMPTS) {
            exposureStatus = "AUTO (setting manual exposure FAILED) - expect blur when moving";
            cameraConfigured = true;
            return true;
        }

        // Step 1: switch to manual, then come back next loop to set the value
        if (exposure.getMode() != ExposureControl.Mode.Manual) {
            exposure.setMode(ExposureControl.Mode.Manual);
            return false;
        }

        // Step 2: exposure value, kept inside what the camera supports
        if (!setExposureMs(CameraConfig.CAMERA_EXPOSURE_MS)) {
            return false;
        }

        // Step 3: gain
        setGain(CameraConfig.CAMERA_GAIN);

        cameraConfigured = true;
        return true;
    }

    /**
     * Sets the exposure time now. Only works once the camera is streaming.
     *
     * @return false if the camera refused
     */
    public boolean setExposureMs(long requestedMs) {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return false;
        }
        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        if (exposure == null) {
            return false;
        }
        long ms = Math.max(
                Math.max(1, exposure.getMinExposure(TimeUnit.MILLISECONDS)),
                Math.min(exposure.getMaxExposure(TimeUnit.MILLISECONDS), requestedMs));
        if (!exposure.setExposure(ms, TimeUnit.MILLISECONDS)) {
            return false;
        }
        exposureMs = ms;
        updateExposureStatus();
        return true;
    }

    /** Sets the camera gain now, clipped to what the camera supports. */
    public boolean setGain(int requested) {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return false;
        }
        GainControl control = visionPortal.getCameraControl(GainControl.class);
        if (control == null) {
            return false;
        }
        int value = (int) Range.clip(requested, control.getMinGain(), control.getMaxGain());
        if (!control.setGain(value)) {
            return false;
        }
        gain = value;
        updateExposureStatus();
        return true;
    }

    /**
     * Lets the camera choose its own exposure (bright picture, but blurs when the
     * robot moves), or goes back to the manual exposure. For diagnosis.
     *
     * @return false if the camera refused
     */
    public boolean setAutoExposure(boolean auto) {
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return false;
        }
        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        if (exposure == null) {
            return false;
        }
        if (!auto) {
            exposure.setMode(ExposureControl.Mode.Manual);
            autoExposure = false;
            updateExposureStatus();
            return true;
        }
        ExposureControl.Mode[] autoModes = {
                ExposureControl.Mode.AperturePriority,
                ExposureControl.Mode.ContinuousAuto,
                ExposureControl.Mode.Auto};
        for (ExposureControl.Mode mode : autoModes) {
            if (exposure.isModeSupported(mode) && exposure.setMode(mode)) {
                autoExposure = true;
                exposureStatus = "AUTO (" + mode + ") - blurs when the robot moves";
                return true;
            }
        }
        return false;
    }

    public boolean isAutoExposure() {
        return autoExposure;
    }

    /**
     * Saves the next camera picture on the Control Hub as
     * /sdcard/FIRST/NAME.jpg so it can be copied off and looked at.
     * The result shows on the "Snapshot" telemetry line.
     */
    public void saveSnapshot(String name) {
        brightnessProbe.requestSnapshot(SNAPSHOT_FOLDER + name + ".jpg");
    }

    public void setDecimation(float decimation) {
        aprilTag.setDecimation(decimation);
    }

    private long exposureMs = -1;
    private int gain = -1;
    private boolean autoExposure = false;

    private void updateExposureStatus() {
        exposureStatus = "manual " + exposureMs + " ms, "
                + (gain >= 0 ? "gain " + gain : "default gain");
    }

    public long getExposureMs() {
        return exposureMs;
    }

    public int getGain() {
        return gain;
    }

    /** For telemetry: whether manual exposure was applied. */
    public String getExposureStatus() {
        return exposureStatus;
    }

    /**
     * @return the best matching cluster from a NEW camera frame, or null if there
     *         is no new frame yet or the new frame has no matching cluster
     */
    public AprilTagClusterDetection pollFresh() {
        List<AprilTagDetection> detections = nextFrame();
        if (detections == null) {
            return null;
        }
        seen.clear();

        String wanted = CameraConfig.TARGET_CLUSTER.isEmpty()
                ? null
                : alliancePrefix + " " + CameraConfig.TARGET_CLUSTER.toUpperCase();

        AprilTagClusterDetection best = null;
        double bestScore = Double.NEGATIVE_INFINITY;

        for (AprilTagDetection detection : detections) {
            if (detection instanceof AprilTagSingleDetection) {
                seen.add("tag id " + ((AprilTagSingleDetection) detection).id
                        + ": IGNORED, not a BioBuzz goal tag (those are 30-45)");
                continue;
            }
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

            if (cluster.metadata == null || cluster.metadata.name == null) {
                continue;
            }
            String name = cluster.metadata.name.toUpperCase();

            if (cluster.ftcPose == null) {
                seen.add(name + ": IGNORED, no position solved");
                continue;
            }
            if (!name.startsWith(alliancePrefix)) {
                seen.add(name + ": IGNORED, other alliance (tracking " + alliancePrefix + ")");
                continue;
            }
            if (wanted != null && !name.equals(wanted)) {
                seen.add(name + ": IGNORED, only tracking " + wanted);
                continue;
            }
            // Ignore upside-down (unscorable) CELLS
            if (Math.abs(cluster.ftcPose.roll) >= 90) {
                seen.add(String.format(
                        "%s: IGNORED, upside down (roll %.0f). Is the camera mounted upside down?",
                        name, cluster.ftcPose.roll));
                continue;
            }

            seen.add(String.format("%s: TRACKING, %d%% of its tags, range %.0f",
                    name, cluster.percentClusterFound, cluster.ftcPose.range));

            // Prefer a cluster with more visible tags
            double score = cluster.percentClusterFound;
            if (score > bestScore) {
                bestScore = score;
                best = cluster;
            }
        }
        return best;
    }

    /**
     * Every goal tag group in a NEW camera frame, of either alliance and whichever
     * way up it is. Used by the goal tip check, which needs to see a goal that has
     * fallen over. Use this or pollFresh() in an opmode, not both: each new frame
     * is handed out only once.
     *
     * @return the groups whose position was solved (may be empty), or null if
     *         there is no new frame yet
     */
    public List<AprilTagClusterDetection> pollFreshClusters() {
        List<AprilTagDetection> detections = nextFrame();
        if (detections == null) {
            return null;
        }
        seen.clear();

        List<AprilTagClusterDetection> clusters = new ArrayList<>();
        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
            if (cluster.metadata == null || cluster.metadata.name == null
                    || cluster.ftcPose == null
                    || cluster.rawPose == null || cluster.rawPose.R == null) {
                continue;
            }
            seen.add(String.format("%s: %d%% of its tags, range %.0f",
                    cluster.metadata.name, cluster.percentClusterFound, cluster.ftcPose.range));
            clusters.add(cluster);
        }
        return clusters;
    }

    /** The detections of the next camera frame not handed out yet, or null if there is none. */
    private List<AprilTagDetection> nextFrame() {
        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) {
            return null;
        }

        // The very first list is an empty placeholder, not a camera frame
        if (firstPoll) {
            firstPoll = false;
            return null;
        }

        frames++;
        lastFrameNanos = System.nanoTime();
        if (!detections.isEmpty()) {
            framesWithAnyTag++;
        }
        return detections;
    }

    /**
     * Stops or restarts looking for tags. The camera keeps running. Looking for
     * tags is the expensive part, so turn it off when the answer is no longer
     * needed and the processor is wanted for driving.
     */
    public void setDetecting(boolean on) {
        visionPortal.setProcessorEnabled(aprilTag, on);
    }

    /** Shows the camera's health and everything it saw in the newest frame. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Camera", visionPortal.getCameraState());
        if (frames == 0) {
            telemetry.addLine("NO PICTURES ARRIVING YET from the camera");
        } else if (System.nanoTime() - lastFrameNanos > NO_FRAMES_NANOS) {
            telemetry.addLine(String.format(
                    "PICTURES STOPPED %.1f s ago: camera stalled. Re-plug the camera USB or restart the robot.",
                    (System.nanoTime() - lastFrameNanos) / 1e9));
        }
        if (brightnessProbe.getError() != null) {
            telemetry.addData("Brightness check failed", brightnessProbe.getError());
        }
        telemetry.addData("Vision FPS", "%.1f", getFps());
        telemetry.addData("Exposure", exposureStatus);

        double brightness = brightnessProbe.getBrightness();
        String verdict;
        if (brightness < 0) {
            verdict = "no picture yet";
        } else if (brightness < 25) {
            verdict = "TOO DARK to find tags: raise exposure or gain";
        } else if (brightness < 50) {
            verdict = "dark, tags may be missed";
        } else if (brightness > 225) {
            verdict = "TOO BRIGHT, washed out: lower exposure or gain";
        } else if (brightnessProbe.getContrast() < 8) {
            verdict = "flat picture, nothing to see (lens cap? pointing at a blank wall?)";
        } else {
            verdict = "ok";
        }
        telemetry.addData("Picture", "brightness %.0f of 255, contrast %.0f, %d x %d: %s",
                brightness, brightnessProbe.getContrast(),
                brightnessProbe.getWidth(), brightnessProbe.getHeight(), verdict);
        telemetry.addData("Sharpness", "%.0f (higher = sharper; if the lens can be"
                + " turned, focus it for the highest number)", brightnessProbe.getSharpness());
        telemetry.addData("Snapshot", brightnessProbe.getSnapshotStatus());
        telemetry.addData("Frames with any tag", "%d of %d", framesWithAnyTag, frames);
        if (seen.isEmpty()) {
            telemetry.addLine("Sees: no tags in the newest frame");
        }
        for (String line : seen) {
            telemetry.addLine("Sees " + line);
        }
    }

    public float getFps() {
        return visionPortal.getFps();
    }

    public void close() {
        visionPortal.close();
    }
}
