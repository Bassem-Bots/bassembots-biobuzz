package org.firstinspires.ftc.teamcode.helpers;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.teamcode.config.CameraConfig;
import org.firstinspires.ftc.teamcode.config.TipConfig;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

import java.util.ArrayList;
import java.util.List;

/**
 * Watches the goal with the camera to find out whether the first shots tipped it.
 *
 * How to use it in an autonomous opmode:
 *   1. Call update() every loop, both while waiting for start and while running.
 *      Before start it keeps remembering what the goal looks like.
 *   2. Call lockBefore() when the match starts. The robot must still be standing
 *      where it will shoot from, and must not drive until the check is done.
 *   3. Put check() in the routine straight after the first shots.
 *   4. Ask tipped() to choose what to do next.
 *
 * If the camera is missing, stalls or cannot see the goal, tipped() is false, so
 * the autonomous carries on exactly as it would without a tip check.
 */
public class GoalTipWatch {

    private enum Stage { BEFORE, SHOOTING, CHECKING, DECIDED }

    // null when the check is switched off or the camera could not be opened
    private final TurretVision vision;
    private final String offReason;
    private final TipJudge judge = new TipJudge();

    private Stage stage = Stage.BEFORE;
    private long checkStartNanos = 0;

    public GoalTipWatch(HardwareMap hardwareMap) {
        TurretVision opened = null;
        String why = "";
        if (!TipConfig.ENABLED) {
            why = "switched off in TipConfig";
        } else {
            try {
                // No alliance: the goal is whichever tag group is on the shooting line
                opened = new TurretVision(hardwareMap, "");
            } catch (RuntimeException e) {
                // Not in the robot configuration, or unplugged: run without it
                why = "camera \"" + CameraConfig.CAMERA_NAME + "\" not found";
            }
        }
        vision = opened;
        offReason = why;
    }

    /** Call once per loop. */
    public void update() {
        if (vision == null) {
            return;
        }
        vision.configureCameraIfReady();

        List<AprilTagClusterDetection> clusters = vision.pollFreshClusters();
        if (clusters != null) {
            if (stage == Stage.BEFORE) {
                judge.addBefore(toSightings(clusters));
            } else if (stage == Stage.CHECKING) {
                judge.addAfter(toSightings(clusters));
            }
            // SHOOTING and DECIDED: the picture is thrown away. Balls are in the air
            // or the answer is already in.
        }

        if (stage == Stage.CHECKING) {
            boolean enough = judge.afterPictures() >= TipConfig.CHECK_PICTURES;
            boolean tooLong = (System.nanoTime() - checkStartNanos) / 1e6
                    >= TipConfig.CHECK_TIMEOUT_MS;
            if (enough || tooLong) {
                judge.decide(TipConfig.TIP_ANGLE_DEG, TipConfig.TIP_SHIFT_IN,
                        TipConfig.TIPPED_WHEN_TAGS_VANISH);
                stage = Stage.DECIDED;
            }
        }
    }

    /** Stops updating the "before" pictures. Call when the match starts. */
    public void lockBefore() {
        if (stage == Stage.BEFORE) {
            stage = Stage.SHOOTING;
        }
    }

    /** Starts looking at the goal again. The answer arrives a few pictures later. */
    public void startCheck() {
        judge.clearAfter();
        checkStartNanos = System.nanoTime();
        stage = Stage.CHECKING;
    }

    /** Forgets everything and goes back to remembering what the goal looks like. */
    public void reset() {
        judge.reset();
        stage = Stage.BEFORE;
        if (vision != null) {
            vision.setDetecting(true);
        }
    }

    /**
     * For the autonomous routine, straight after the first shots: lets the goal
     * settle, looks at it, and finishes once there is an answer. Takes about a
     * second, and never longer than SETTLE_MS + CHECK_TIMEOUT_MS.
     */
    public Command check() {
        if (vision == null) {
            return instant(() -> stage = Stage.DECIDED);
        }
        return sequential(
                waitMs(TipConfig.SETTLE_MS),
                instant(this::startCheck),
                waitUntil(this::isDecided),
                // Finding tags is heavy work: leave the processor to the driving
                instant(() -> vision.setDetecting(false)));
    }

    public boolean isDecided() {
        return stage == Stage.DECIDED;
    }

    /** True only when the camera positively says the goal tipped. */
    public boolean tipped() {
        return stage == Stage.DECIDED && judge.verdict() == TipJudge.Verdict.TIPPED;
    }

    /** The answer and what the camera measured, for example "TIPPED (RED SCORING turned 62 deg, moved 11.0 in)". */
    public String result() {
        return judge.verdict() + " (" + judge.reason() + ")";
    }

    public void addTelemetry(Telemetry telemetry) {
        if (vision == null) {
            telemetry.addData("Tip check", "OFF (%s): assurance shots will be fired", offReason);
            return;
        }
        switch (stage) {
            case BEFORE:
                telemetry.addData("Tip check", "%s: %s", judge.beforeSummary(),
                        judge.ready() ? "READY" : "NOT READY, assurance shots will be fired");
                break;
            case SHOOTING:
                telemetry.addData("Tip check", "%s, waiting for the first shots",
                        judge.ready() ? "ready" : "goal was NOT in view");
                break;
            case CHECKING:
                telemetry.addData("Tip check", "looking at the goal...");
                break;
            default:
                telemetry.addData("Tip check", result());
                telemetry.addData("Balls", tipped()
                        ? "KEEPING them, no assurance shots"
                        : "firing the assurance shots");
        }
    }

    /** Everything the camera reports, for the Tip Check opmode. */
    public void addCameraTelemetry(Telemetry telemetry) {
        if (vision != null) {
            vision.addTelemetry(telemetry);
        }
    }

    public void close() {
        if (vision != null) {
            vision.close();
        }
    }

    private static List<GoalSighting> toSightings(List<AprilTagClusterDetection> clusters) {
        List<GoalSighting> sightings = new ArrayList<>();
        for (AprilTagClusterDetection cluster : clusters) {
            MatrixF r = cluster.rawPose.R;
            double[] rotation = new double[9];
            for (int row = 0; row < 3; row++) {
                for (int col = 0; col < 3; col++) {
                    rotation[row * 3 + col] = r.get(row, col);
                }
            }
            sightings.add(new GoalSighting(
                    cluster.metadata.name,
                    cluster.percentClusterFound,
                    TurretMath.levelBearingDeg(cluster.ftcPose.x, cluster.ftcPose.y,
                            cluster.ftcPose.z, CameraConfig.CAMERA_PITCH_DEG),
                    cluster.ftcPose.x, cluster.ftcPose.y, cluster.ftcPose.z,
                    rotation));
        }
        return sightings;
    }
}
