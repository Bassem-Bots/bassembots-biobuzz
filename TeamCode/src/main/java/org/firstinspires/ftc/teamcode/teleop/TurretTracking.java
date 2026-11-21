package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretConstants;
import org.firstinspires.ftc.teamcode.helpers.TurretTracker;

/**
 * Turret tracking test opmode (RED clusters, no driving). Tune the position loop
 * in "Turret Tuner" first, then use this to check tracking and tune kV.
 *
 * Gamepad 1:
 *   Left trigger / right trigger / X   intake / shoot / reverse
 *   Dpad up / down                     kV +/-  (raise if the turret lags a robot spin)
 *   Y / A                              kP +/-
 *   B (press)                          forget the target and re-acquire
 *   Hold left bumper                   fine steps
 */
@TeleOp(name = "Turret Tracking", group = "Linear Opmode")
public class TurretTracking extends LinearOpMode {

    private boolean lastUp, lastDown, lastY, lastA, lastB;

    @Override
    public void runOpMode() throws InterruptedException {

        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        Turret turret = new Turret(robot.shooterTurnMotor);
        IntakeShooter intakeShooter = new IntakeShooter(
                robot.shooterMotor,
                robot.intakeMotor,
                robot.transferMotor
        );
        TurretTracker tracker = new TurretTracker(hardwareMap, turret, "RED");

        long lastLoopNanos = System.nanoTime();

        telemetry.addLine("BIOBUZZ Red Turret Initialized");
        telemetry.addLine("Tracking RED AprilTag Clusters");
        telemetry.addLine("Tune: dpad up/down = kV, Y/A = kP, hold LB = fine steps");
        telemetry.addLine("B = forget target");
        telemetry.addLine("Left trigger = intake, Right trigger = shoot (spin up, then feed),");
        telemetry.addLine("X = reverse intake/transfer");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                long now = System.nanoTime();
                double loopHz = 1e9 / Math.max(1, now - lastLoopNanos);
                lastLoopNanos = now;

                updateTuning(tracker);

                tracker.update();

                intakeShooter.update(
                        gamepad1.left_trigger > 0.1,
                        gamepad1.right_trigger > 0.1,
                        gamepad1.x
                );

                telemetry.addData("Intake/Shooter", intakeShooter.getState());
                tracker.addTelemetry(telemetry);
                telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
                telemetry.addData("Motor Power", "%.4f", turret.getPower());
                telemetry.addData("kV (dpad)", "%.5f", TurretConstants.kV);
                telemetry.addData("kP (Y/A)", "%.4f", TurretConstants.kP);
                telemetry.addData("Loop Hz", "%.0f", loopHz);

                double deg = turret.getDegrees();
                if (deg >= TurretConstants.MAX_LIMIT_DEG || deg <= TurretConstants.MIN_LIMIT_DEG) {
                    telemetry.addLine("AT SOFT LIMIT");
                }

                telemetry.update();
            }
        } finally {
            turret.stop();
            intakeShooter.stop();
            tracker.close();
        }
    }

    // Edge-detected so each press changes a gain once. Values reset to
    // TurretConstants defaults on restart, so copy final numbers back into that file.
    private void updateTuning(TurretTracker tracker) {

        double scale = gamepad1.left_bumper ? 0.1 : 1.0;

        if (gamepad1.dpad_up && !lastUp) {
            TurretConstants.kV += 0.0001 * scale;
        }
        if (gamepad1.dpad_down && !lastDown) {
            TurretConstants.kV = Math.max(0, TurretConstants.kV - 0.0001 * scale);
        }
        if (gamepad1.y && !lastY) {
            TurretConstants.kP += 0.001 * scale;
        }
        if (gamepad1.a && !lastA) {
            TurretConstants.kP = Math.max(0, TurretConstants.kP - 0.001 * scale);
        }
        if (gamepad1.b && !lastB) {
            tracker.reset();
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
    }
}
