package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretConstants;

/**
 * Turret position-loop tuner. No camera involved: tune this first, then tracking.
 *
 * Gamepad 1:
 *   Dpad left / up / right   target -45 / 0 / +45 degrees
 *   Y / A                    kP +/-
 *   B / X                    kD +/-
 *   Bumpers                  kS +/- (right = more)
 *   Hold left trigger        fine steps
 *
 * How to tune:
 *   1. Press dpad right with a hand near stop. If the turret runs AWAY from +45,
 *      motor power and encoder disagree: fix the motor direction / wiring.
 *   2. Raise kP until a 45 degree step overshoots, then back off about 20%.
 *   3. Raise kD until the overshoot is gone.
 *   4. If it stops short of the target, raise kS a little. If it buzzes at rest, lower it.
 *   Goal: 45 degree step settles within 1 degree in under 0.4 s, quiet at rest.
 *   Values reset on restart, so copy the final numbers into TurretConstants.
 */
@TeleOp(name = "Turret Tuner", group = "Linear Opmode")
public class TeleMain extends LinearOpMode {

    private boolean lastY, lastA, lastB, lastX, lastLb, lastRb;

    @Override
    public void runOpMode() throws InterruptedException {
        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init(); // Resets the turret encoder to 0 at its physical starting orientation
        robot.enableManualBulkCaching();

        Turret turret = new Turret(robot.shooterTurnMotor);

        double targetDeg = 0;
        long lastLoopNanos = System.nanoTime();

        telemetry.addLine("Turret Tuner: dpad left/up/right = -45 / 0 / +45");
        telemetry.addLine("Y/A = kP, B/X = kD, bumpers = kS, hold LT = fine");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                long now = System.nanoTime();
                double loopHz = 1e9 / Math.max(1, now - lastLoopNanos);
                lastLoopNanos = now;

                if (gamepad1.dpad_left) {
                    targetDeg = -45;
                } else if (gamepad1.dpad_up) {
                    targetDeg = 0;
                } else if (gamepad1.dpad_right) {
                    targetDeg = 45;
                }

                updateTuning();

                turret.holdAngle(targetDeg, 0);

                telemetry.addData("Target", "%.1f", targetDeg);
                telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
                telemetry.addData("Encoder ticks", "%d (target %.0f)",
                        turret.getTicks(), targetDeg * TurretConstants.TICKS_PER_DEGREE);
                telemetry.addData("Error", "%.2f", targetDeg - turret.getDegrees());
                telemetry.addData("Motor Power", "%.3f", turret.getPower());
                telemetry.addData("kP (Y/A)", "%.4f", TurretConstants.kP);
                telemetry.addData("kD (B/X)", "%.5f", TurretConstants.kD);
                telemetry.addData("kS (bumpers)", "%.3f", TurretConstants.kS);
                telemetry.addData("Loop Hz", "%.0f", loopHz);
                telemetry.update();
            }
        } finally {
            turret.stop();
        }
    }

    // Edge-detected so each press changes a gain once.
    private void updateTuning() {
        double scale = gamepad1.left_trigger > 0.5 ? 0.1 : 1.0;

        if (gamepad1.y && !lastY) {
            TurretConstants.kP += 0.001 * scale;
        }
        if (gamepad1.a && !lastA) {
            TurretConstants.kP = Math.max(0, TurretConstants.kP - 0.001 * scale);
        }
        if (gamepad1.b && !lastB) {
            TurretConstants.kD += 0.0002 * scale;
        }
        if (gamepad1.x && !lastX) {
            TurretConstants.kD = Math.max(0, TurretConstants.kD - 0.0002 * scale);
        }
        if (gamepad1.right_bumper && !lastRb) {
            TurretConstants.kS += 0.01 * scale;
        }
        if (gamepad1.left_bumper && !lastLb) {
            TurretConstants.kS = Math.max(0, TurretConstants.kS - 0.01 * scale);
        }

        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastX = gamepad1.x;
        lastLb = gamepad1.left_bumper;
        lastRb = gamepad1.right_bumper;
    }
}
