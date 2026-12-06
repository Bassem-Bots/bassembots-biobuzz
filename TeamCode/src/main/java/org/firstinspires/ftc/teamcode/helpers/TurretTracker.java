package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.CameraConfig;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Keeps the turret pointed at an alliance AprilTag cluster while the robot moves.
 *
 * How it works:
 *   - The turret holds a direction in the FIELD, not a camera bearing. Every loop
 *     the Pinpoint heading is subtracted, so when the robot spins the turret
 *     counter-rotates straight away without waiting for the camera.
 *   - Each new camera frame only CORRECTS that field direction. The correction uses
 *     the turret angle and heading from when the frame was captured, so camera
 *     delay does not make the loop overshoot.
 *   - Losing the tag does not stop the turret. It keeps holding the last known
 *     direction until the tag is seen again or reset() is called.
 */
public class TurretTracker {

    private static final long MAX_FRAME_AGE_NANOS = 500_000_000L;

    private final Turret turret;
    private final TurretVision vision;
    private final GoBildaPinpointDriver pinpoint;
    private final AngleHistory history = new AngleHistory(64);

    private boolean hasAim = false;
    private double fieldAimDeg = 0;

    private long lastSeenNanos = 0;
    private double frameAgeMs = 0;
    private boolean usedLatencyFallback = false;
    private boolean pinpointReady = false;
    private double headingDeg = 0;
    private double headingVelDegPerSec = 0;
    private double posXIn = 0;
    private double posYIn = 0;
    private boolean hasPose = false;
    private String lastCluster = "";
    private double lastBearing = 0;
    private double lastRange = 0;
    private boolean hasRange = false;

    /**
     * @param alliancePrefix "RED" or "BLUE"
     */
    public TurretTracker(HardwareMap hardwareMap, Turret turret, String alliancePrefix) {
        this.turret = turret;
        this.vision = new TurretVision(hardwareMap, alliancePrefix);

        GoBildaPinpointDriver found;
        try {
            found = hardwareMap.get(GoBildaPinpointDriver.class, HardwareConfig.PINPOINT);
        } catch (RuntimeException e) {
            // Not in the robot configuration: track on vision alone
            found = null;
        }
        this.pinpoint = found;
    }

    /** Call once per loop while tracking. */
    public void update() {
        update(true);
    }

    /**
     * Call once per loop. Reads the camera and the heading and keeps the aim up to date.
     *
     * @param driveTurret false to only measure the aim (for turning the whole robot
     *                    with getAimErrorDeg()) and leave the turret alone
     */
    public void update(boolean driveTurret) {
        readHeading();

        long now = System.nanoTime();
        history.add(now, turret.getDegrees(), headingDeg);

        vision.configureCameraIfReady();
        AprilTagClusterDetection detection = vision.pollFresh();

        if (detection != null) {
            // Look up where the turret and robot were when this frame was captured
            long frameTime = detection.frameAcquisitionNanoTime;
            long age = now - frameTime;
            usedLatencyFallback = age < 0 || age > MAX_FRAME_AGE_NANOS;
            if (usedLatencyFallback) {
                frameTime = now - (long) (CameraConfig.CAMERA_LATENCY_FALLBACK_SEC * 1e9);
            }
            double[] then = history.at(frameTime);

            // The camera is tilted up, so turn its reading into a level left/right angle
            double bearing = TurretMath.levelBearingDeg(
                    detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z,
                    CameraConfig.CAMERA_PITCH_DEG);
            double measured = TurretMath.fieldAimDeg(then[1], then[0], bearing);

            // A bad pose must not poison the aim: ignore that frame
            if (!Double.isNaN(measured) && !Double.isInfinite(measured)) {
                if (hasAim) {
                    fieldAimDeg = TurretMath.blendAim(
                            fieldAimDeg, measured, TurretConfig.AIM_FILTER_ALPHA);
                } else {
                    fieldAimDeg = measured;
                    hasAim = true;
                }

                lastSeenNanos = now;
                frameAgeMs = (now - frameTime) / 1e6;
                lastCluster = detection.metadata.name;
                lastBearing = bearing;
                lastRange = detection.ftcPose.range;
                hasRange = true;
            }
        }

        if (!driveTurret) {
            return;
        }
        if (hasAim) {
            // Aim a little inside the soft limits so overshoot does not land past them
            turret.holdAngle(TurretMath.wrapIntoLimits(
                    TurretMath.turretTargetDeg(fieldAimDeg, headingDeg),
                    turret.getDegrees(),
                    TurretConfig.MIN_LIMIT_DEG + TurretConfig.LIMIT_MARGIN_DEG,
                    TurretConfig.MAX_LIMIT_DEG - TurretConfig.LIMIT_MARGIN_DEG));
        } else {
            turret.stop();
        }
    }

    /**
     * How far the shooter has to turn to face the goal, in degrees, using the latest
     * heading. Positive = the goal is counter-clockwise (to the left). Only
     * meaningful when hasAim() is true.
     */
    public double getAimErrorDeg() {
        return TurretMath.wrap180(
                TurretMath.turretTargetDeg(fieldAimDeg, headingDeg) - turret.getDegrees());
    }

    /** Milliseconds since the goal tags were last measured. Huge if never. */
    public double getMsSinceSeen() {
        return hasAim ? (System.nanoTime() - lastSeenNanos) / 1e6 : Double.MAX_VALUE;
    }

    /**
     * Forgets the current aim. The turret stops until the tag is seen again.
     * Call when leaving manual control so it does not snap back to an old direction.
     */
    public void reset() {
        hasAim = false;
        // Samples from before the gap are stale and must not be matched to new frames
        history.clear();
    }

    /**
     * True once a goal tag has been measured. Stays true after the tag is lost or
     * the aim is reset, so the shooter keeps the last distance it knew.
     */
    public boolean hasRange() {
        return hasRange;
    }

    /** Distance to the goal tags in inches, from the newest picture that showed them. */
    public double getRangeIn() {
        return lastRange;
    }

    public boolean hasAim() {
        return hasAim;
    }

    /**
     * Tells the Pinpoint where the robot is on the field. The robot must be standing
     * still. Does nothing if there is no Pinpoint.
     */
    public void setStartPose(double xIn, double yIn, double headingDeg) {
        if (pinpoint == null) {
            return;
        }
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
        posXIn = xIn;
        posYIn = yIn;
        hasPose = true;
    }

    /** True once the Pinpoint has given a field position (it must be working). */
    public boolean hasPose() {
        return pinpoint != null && pinpointReady && hasPose;
    }

    /** Robot field position from the Pinpoint, in inches. */
    public double getPoseXIn() {
        return posXIn;
    }

    public double getPoseYIn() {
        return posYIn;
    }

    private void readHeading() {
        if (pinpoint == null) {
            headingDeg = 0;
            headingVelDegPerSec = 0;
            return;
        }
        pinpoint.update();

        // Unplugged, calibrating or a failed read: do not trust the numbers. Keep the
        // last good heading and stop feeding forward, so tracking carries on from vision.
        pinpointReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        if (!pinpointReady) {
            headingVelDegPerSec = 0;
            return;
        }

        double heading = pinpoint.getHeading(UnnormalizedAngleUnit.DEGREES);
        double velocity = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);

        double x = pinpoint.getPosX(DistanceUnit.INCH);
        double y = pinpoint.getPosY(DistanceUnit.INCH);
        if (!Double.isNaN(x) && !Double.isInfinite(x) && !Double.isNaN(y) && !Double.isInfinite(y)) {
            posXIn = x;
            posYIn = y;
            hasPose = true;
        }

        // A bad I2C read must not throw the turret around: keep the last good values
        if (!Double.isNaN(heading) && !Double.isInfinite(heading)) {
            headingDeg = heading;
        }
        headingVelDegPerSec =
                Double.isNaN(velocity) || Double.isInfinite(velocity) ? 0 : velocity;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (pinpoint == null) {
            telemetry.addLine("PINPOINT MISSING - vision only");
        } else if (!pinpointReady) {
            telemetry.addLine("PINPOINT NOT RESPONDING - vision only");
        }
        if (!hasAim) {
            telemetry.addData("Tracking", "NO TARGET YET");
        } else {
            double sinceSeenMs = (System.nanoTime() - lastSeenNanos) / 1e6;
            telemetry.addData("Tracking",
                    sinceSeenMs < 250 ? "LOCKED" : "HOLDING LAST DIRECTION");
            telemetry.addData("Since seen ms", "%.0f", sinceSeenMs);
            telemetry.addData("Cluster", lastCluster);
            telemetry.addData("Bearing", "%.2f", lastBearing);
            telemetry.addData("Range", "%.2f", lastRange);
            telemetry.addData("Frame age ms", "%.0f%s",
                    frameAgeMs, usedLatencyFallback ? " (fallback)" : "");
        }
        vision.addTelemetry(telemetry);
        telemetry.addData("Field position", "x %.1f  y %.1f in", posXIn, posYIn);
        telemetry.addData("Heading", "%.1f", headingDeg);
        telemetry.addData("Heading rate", "%.0f", headingVelDegPerSec);
    }

    public void close() {
        vision.close();
    }
}
