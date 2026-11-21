package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretConstants;
import org.firstinspires.ftc.teamcode.helpers.TurretVision;

import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

@TeleOp(name = "Turret Tracking", group = "Linear Opmode")
public class TurretTracking extends LinearOpMode {

    // ---------------- HARDWARE ----------------

    private RobotHardware robot;
    private Turret turret;
    private IntakeShooter intakeShooter;

    // ---------------- APRILTAG VISION ----------------

    // Forget the target if no frame has shown it for this long
    private static final long LOST_TIMEOUT_NANOS = 250_000_000L;

    private TurretVision vision;
    private AprilTagClusterDetection target;
    private long lastSeenNanos;
    private long lastLoopNanos = System.nanoTime();
    private double frameAgeMs;

    @Override
    public void runOpMode() throws InterruptedException {

        robot = new RobotHardware(hardwareMap);
        robot.init();

        turret = new Turret(robot.shooterTurnMotor);
        intakeShooter = new IntakeShooter(
                robot.shooterMotor,
                robot.intakeMotor,
                robot.transferMotor
        );

        vision = new TurretVision(hardwareMap, "RED");

        telemetry.addLine("BIOBUZZ Red Turret Initialized");
        telemetry.addLine("Tracking RED AprilTag Clusters");
        telemetry.addLine("Tune: dpad up/down = kP, dpad left/right = kD,");
        telemetry.addLine("      bumpers = kS, hold A = fine steps,");
        telemetry.addLine("      B = flip tracking direction");
        telemetry.addLine("Left trigger = intake, Right trigger = shoot (spin up, then feed),");
        telemetry.addLine("X = reverse intake/transfer");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                long loopStart = System.nanoTime();
                double loopHz = 1e9 / Math.max(1, loopStart - lastLoopNanos);
                lastLoopNanos = loopStart;

                vision.configureCameraIfReady();

                // Null unless a new camera frame arrived with a RED cluster in it
                AprilTagClusterDetection fresh = vision.pollFresh();
                if (fresh != null) {
                    target = fresh;
                    lastSeenNanos = loopStart;
                    frameAgeMs = (loopStart - fresh.frameAcquisitionNanoTime) / 1e6;
                } else if (loopStart - lastSeenNanos > LOST_TIMEOUT_NANOS) {
                    target = null;
                }

                updateTuning();

                if (fresh != null) {
                    turret.track(fresh.ftcPose.bearing);
                } else if (target == null) {
                    turret.stop();
                }

                intakeShooter.update(
                        gamepad1.left_trigger > 0.1,
                        gamepad1.right_trigger > 0.1,
                        gamepad1.x
                );

                telemetry.addData("Intake/Shooter", intakeShooter.getState());

                telemetry.addData(
                        "Target Found",
                        target != null
                );

                if (target != null) {

                    telemetry.addData(
                            "Cluster",
                            target.metadata.name
                    );

                    telemetry.addData(
                            "Bearing",
                            "%.2f",
                            target.ftcPose.bearing
                    );

                    telemetry.addData(
                            "Roll",
                            "%.2f",
                            target.ftcPose.roll
                    );

                    telemetry.addData(
                            "Range",
                            "%.2f",
                            target.ftcPose.range
                    );

                    telemetry.addData(
                            "Cluster Visible",
                            "%d%%",
                            target.percentClusterFound
                    );
                }

                telemetry.addData("Vision FPS", "%.1f", vision.getFps());
                telemetry.addData("Loop Hz", "%.0f", loopHz);
                telemetry.addData("Frame age ms", "%.0f", frameAgeMs);
                telemetry.addData("Since seen ms", "%.0f", (loopStart - lastSeenNanos) / 1e6);

                telemetry.addData(
                        "Turret Angle",
                        "%.2f",
                        turret.getDegrees()
                );

                telemetry.addData(
                        "Motor Power",
                        "%.4f",
                        turret.getPower()
                );

                telemetry.addData("kP", "%.4f", TurretConstants.kP);
                telemetry.addData("kD", "%.5f", TurretConstants.kD);
                telemetry.addData("kS", "%.3f", TurretConstants.kS);
                telemetry.addData("Track Sign (B flips)", "%.0f", TurretConstants.TRACK_SIGN);

                double deg = turret.getDegrees();
                if (deg >= TurretConstants.MAX_LIMIT_DEG || deg <= TurretConstants.MIN_LIMIT_DEG) {
                    telemetry.addLine("AT SOFT LIMIT - if it ran away from the target, press B to flip direction");
                }

                telemetry.update();
            }
        } finally {
            turret.stop();
            intakeShooter.stop();
            vision.close();
        }
    }

    // ---------------- LIVE TUNING ----------------
    // Edge-detected so each press changes a gain once. Values reset to
    // TurretConstants defaults on restart, so copy final numbers back into that file.

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLb, lastRb, lastB;

    private void updateTuning() {

        double scale = gamepad1.a ? 0.1 : 1.0;

        if (gamepad1.dpad_up && !lastUp) {
            TurretConstants.kP += 0.001 * scale;
        }
        if (gamepad1.dpad_down && !lastDown) {
            TurretConstants.kP = Math.max(0, TurretConstants.kP - 0.001 * scale);
        }
        if (gamepad1.dpad_right && !lastRight) {
            TurretConstants.kD += 0.0005 * scale;
        }
        if (gamepad1.dpad_left && !lastLeft) {
            TurretConstants.kD = Math.max(0, TurretConstants.kD - 0.0005 * scale);
        }
        if (gamepad1.right_bumper && !lastRb) {
            TurretConstants.kS += 0.01 * scale;
        }
        if (gamepad1.left_bumper && !lastLb) {
            TurretConstants.kS = Math.max(0, TurretConstants.kS - 0.01 * scale);
        }

        if (gamepad1.b && !lastB) {
            TurretConstants.TRACK_SIGN = -TurretConstants.TRACK_SIGN;
        }

        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
    }
}
