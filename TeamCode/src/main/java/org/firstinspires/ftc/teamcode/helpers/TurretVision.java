package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.CameraConfig;
import android.util.Size;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
import java.util.concurrent.TimeUnit;

/**
 * Turret camera: finds the AprilTag cluster for one alliance.
 *
 * The camera runs with a short manual exposure so the tag stays sharp while the
 * robot is moving, and only detections from a new frame are ever returned.
 */
public class TurretVision {

    private final String alliancePrefix;
    private final AprilTagProcessor aprilTag;
    private final VisionPortal visionPortal;

    private static final int MAX_CONFIGURE_ATTEMPTS = 50;

    private boolean cameraConfigured = false;
    private int configureAttempts = 0;
    private String exposureStatus = "not set yet (camera starting)";

    /**
     * @param alliancePrefix "RED" or "BLUE"; only clusters whose name starts with it are tracked
     */
    public TurretVision(HardwareMap hardwareMap, String alliancePrefix) {
        this.alliancePrefix = alliancePrefix.toUpperCase();

        // goBILDA Global Shutter USB Camera (3122-0004-0001)
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(
                        CameraConfig.CAMERA_FX,
                        CameraConfig.CAMERA_FY,
                        CameraConfig.CAMERA_CX,
                        CameraConfig.CAMERA_CY)
                .build();
        aprilTag.setDecimation(CameraConfig.APRILTAG_DECIMATION);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, CameraConfig.CAMERA_NAME))
                .setCameraResolution(
                        new Size(CameraConfig.CAMERA_WIDTH, CameraConfig.CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTag)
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
            return false;
        }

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
        long exposureMs = Math.max(
                exposure.getMinExposure(TimeUnit.MILLISECONDS),
                Math.min(exposure.getMaxExposure(TimeUnit.MILLISECONDS),
                        CameraConfig.CAMERA_EXPOSURE_MS));
        if (!exposure.setExposure(exposureMs, TimeUnit.MILLISECONDS)) {
            return false;
        }

        // Step 3: gain
        String gainStatus = "default gain";
        GainControl gain = visionPortal.getCameraControl(GainControl.class);
        if (gain != null) {
            int value = (int) Range.clip(
                    CameraConfig.CAMERA_GAIN, gain.getMinGain(), gain.getMaxGain());
            gainStatus = gain.setGain(value) ? "gain " + value : "gain NOT set";
        }

        exposureStatus = "manual " + exposureMs + " ms, " + gainStatus;
        cameraConfigured = true;
        return true;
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
        List<AprilTagDetection> detections = aprilTag.getFreshDetections();
        if (detections == null) {
            return null;
        }

        AprilTagClusterDetection best = null;
        double bestScore = Double.NEGATIVE_INFINITY;

        for (AprilTagDetection detection : detections) {
            if (!(detection instanceof AprilTagClusterDetection)) {
                continue;
            }
            AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;

            if (cluster.metadata == null || cluster.ftcPose == null) {
                continue;
            }
            String name = cluster.metadata.name;
            if (name == null || !name.toUpperCase().startsWith(alliancePrefix)) {
                continue;
            }
            // Ignore upside-down (unscorable) CELLS
            if (Math.abs(cluster.ftcPose.roll) >= 90) {
                continue;
            }
            // Prefer a cluster with more visible tags
            double score = cluster.percentClusterFound;
            if (score > bestScore) {
                bestScore = score;
                best = cluster;
            }
        }
        return best;
    }

    public float getFps() {
        return visionPortal.getFps();
    }

    public void close() {
        visionPortal.close();
    }
}
