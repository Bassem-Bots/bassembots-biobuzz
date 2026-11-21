package org.firstinspires.ftc.teamcode.helpers;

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

    private boolean cameraConfigured = false;

    /**
     * @param alliancePrefix "RED" or "BLUE"; only clusters whose name starts with it are tracked
     */
    public TurretVision(HardwareMap hardwareMap, String alliancePrefix) {
        this.alliancePrefix = alliancePrefix.toUpperCase();

        // goBILDA Global Shutter USB Camera (3122-0004-0001)
        aprilTag = new AprilTagProcessor.Builder()
                .setLensIntrinsics(
                        TurretConstants.CAMERA_FX,
                        TurretConstants.CAMERA_FY,
                        TurretConstants.CAMERA_CX,
                        TurretConstants.CAMERA_CY)
                .build();
        aprilTag.setDecimation(TurretConstants.APRILTAG_DECIMATION);

        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, TurretConstants.CAMERA_NAME))
                .setCameraResolution(
                        new Size(TurretConstants.CAMERA_WIDTH, TurretConstants.CAMERA_HEIGHT))
                .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                .enableLiveView(false)
                .addProcessor(aprilTag)
                .build();
    }

    /**
     * Applies manual exposure and gain. The camera only accepts these once it is
     * streaming, so call this every loop until it returns true.
     */
    public boolean configureCameraIfReady() {
        if (cameraConfigured) {
            return true;
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            return false;
        }

        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        if (exposure != null) {
            if (exposure.getMode() != ExposureControl.Mode.Manual) {
                exposure.setMode(ExposureControl.Mode.Manual);
            }
            exposure.setExposure(TurretConstants.CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS);
        }

        GainControl gain = visionPortal.getCameraControl(GainControl.class);
        if (gain != null) {
            gain.setGain((int) Range.clip(
                    TurretConstants.CAMERA_GAIN, gain.getMinGain(), gain.getMaxGain()));
        }

        cameraConfigured = true;
        return true;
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
