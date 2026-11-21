package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.DriverConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.ShooterMath;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretTracker;

/**
 * Turret tracking test opmode (no driving). Follows the alliance set in
 * DriverConfig.TEST_ALLIANCE. Tune the position loop
 * in "Turret Tuner" first, then use this to check tracking and tune kV.
 *
 * Gamepad 1:
 *   Left trigger / right trigger / X   intake / shoot / reverse
 *                                      (shooting feeds only while the flywheel is at speed)
 *   B                                  flywheel on / off
 *   Dpad right / left                  flywheel speed +/- 100 rpm
 *   Dpad up / down                     kV +/-  (raise if the turret lags a robot spin)
 *   Y / A                              kP +/-
 *   Back                               forget the target and re-acquire
 *   Hold left bumper                   fine steps
 */
@TeleOp(name = "Turret Tracking", group = "Linear Opmode")
public class TurretTracking extends LinearOpMode {

    private boolean lastUp, lastDown, lastY, lastA, lastB, lastBack, lastLeft, lastRight;
    // Driver's dpad adjustment to the flywheel speed, in rpm
    private double rpmTrim = 0;

    @Override
    public void runOpMode() throws InterruptedException {

        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        Turret turret = new Turret(robot.shooterTurnMotor);
        Flywheel flywheel = new Flywheel(
                robot.shooterMotor, hardwareMap.voltageSensor.iterator().next());
        IntakeShooter intakeShooter = new IntakeShooter(
                flywheel,
                robot.intakeMotor,
                robot.transferMotor
        );
        TurretTracker tracker = new TurretTracker(hardwareMap, turret, DriverConfig.TEST_ALLIANCE);

        long lastLoopNanos = System.nanoTime();

        telemetry.addLine("BIOBUZZ Turret Tracking test");
        telemetry.addLine("Tracking " + DriverConfig.TEST_ALLIANCE + " AprilTag clusters");
        telemetry.addLine("Tune: dpad up/down = kV, Y/A = kP, hold LB = fine steps");
        telemetry.addLine("Back = forget target, B = flywheel on/off, dpad left/right = speed");
        telemetry.addLine("Left trigger = intake, Right trigger = shoot (feeds when at speed),");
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

                if (gamepad1.b && !lastB) {
                    flywheel.setOn(!flywheel.isOn());
                }
                if (gamepad1.dpad_right && !lastRight) {
                    rpmTrim += ShooterConfig.RPM_STEP;
                }
                if (gamepad1.dpad_left && !lastLeft) {
                    rpmTrim -= ShooterConfig.RPM_STEP;
                }
                lastB = gamepad1.b;
                lastRight = gamepad1.dpad_right;
                lastLeft = gamepad1.dpad_left;
                flywheel.setTargetRpm(ShooterMath.targetRpm(
                        tracker.hasRange(), tracker.getRangeIn(), rpmTrim));

                tracker.update();

                intakeShooter.update(
                        gamepad1.left_trigger > DriverConfig.TRIGGER_THRESHOLD,
                        gamepad1.right_trigger > DriverConfig.TRIGGER_THRESHOLD,
                        gamepad1.x
                );

                flywheel.addTelemetry(telemetry);
                telemetry.addData("Speed trim (dpad left/right)", "%+.0f rpm", rpmTrim);
                telemetry.addData("Speed from",
                        ShooterConfig.USE_RANGE_FOR_SPEED && tracker.hasRange()
                                ? "distance table" : "default");
                telemetry.addData("Range to goal", tracker.hasRange()
                        ? String.format("%.0f in", tracker.getRangeIn()) : "no tag seen yet");
                telemetry.addData("Intake / feeder", intakeShooter.getState());
                tracker.addTelemetry(telemetry);
                telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
                telemetry.addData("Motor Power", "%.4f", turret.getPower());
                telemetry.addData("kV (dpad)", "%.5f", TurretConfig.kV);
                telemetry.addData("kP (Y/A)", "%.4f", TurretConfig.kP);
                telemetry.addData("Loop Hz", "%.0f", loopHz);

                double deg = turret.getDegrees();
                if (deg >= TurretConfig.MAX_LIMIT_DEG || deg <= TurretConfig.MIN_LIMIT_DEG) {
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
    // TurretConfig defaults on restart, so copy final numbers back into that file.
    private void updateTuning(TurretTracker tracker) {

        double scale = gamepad1.left_bumper ? 0.1 : 1.0;

        if (gamepad1.dpad_up && !lastUp) {
            TurretConfig.kV += 0.0001 * scale;
        }
        if (gamepad1.dpad_down && !lastDown) {
            TurretConfig.kV = Math.max(0, TurretConfig.kV - 0.0001 * scale);
        }
        if (gamepad1.y && !lastY) {
            TurretConfig.kP += 0.001 * scale;
        }
        if (gamepad1.a && !lastA) {
            TurretConfig.kP = Math.max(0, TurretConfig.kP - 0.001 * scale);
        }
        if (gamepad1.back && !lastBack) {
            tracker.reset();
        }

        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastY = gamepad1.y;
        lastA = gamepad1.a;
        lastBack = gamepad1.back;
    }
}
