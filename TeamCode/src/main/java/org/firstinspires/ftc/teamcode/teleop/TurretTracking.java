package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
 * DriverConfig.TEST_ALLIANCE.
 *
 * Gamepad 1:
 *   Left trigger / right trigger / X   intake / shoot / reverse
 *                                      (shooting does not wait for the flywheel)
 *   B                                  flywheel on / off
 *   Dpad right / left                  flywheel speed +/- 100 rpm
 *   Back                               forget the target and re-acquire
 */
@TeleOp(name = "Turret Tracking", group = "Linear Opmode")
public class TurretTracking extends LinearOpMode {

    private boolean lastB, lastBack, lastLeft, lastRight;
    // Driver's dpad adjustment to the flywheel speed, in rpm
    private double rpmTrim = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        Turret turret = new Turret(robot.shooterTurnMotor);
        Flywheel flywheel = new Flywheel(robot.shooterMotor, robot.shooterMotor2);
        IntakeShooter intakeShooter = new IntakeShooter(
                flywheel,
                robot.intakeMotor,
                robot.transferMotor
        );
        TurretTracker tracker = new TurretTracker(hardwareMap, turret, DriverConfig.TEST_ALLIANCE);

        long lastLoopNanos = System.nanoTime();

        telemetry.addLine("BIOBUZZ Turret Tracking test");
        if (!TurretConfig.ENABLED) {
            telemetry.addLine("TURRET DISABLED (TurretConfig.ENABLED): camera and flywheel only");
        }
        telemetry.addLine("Tracking " + DriverConfig.TEST_ALLIANCE + " AprilTag clusters");
        telemetry.addLine("Back = forget target, B = flywheel on/off, dpad left/right = speed");
        telemetry.addLine("Left trigger = intake, Right trigger = shoot,");
        telemetry.addLine("X = reverse intake/transfer");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                long now = System.nanoTime();
                double loopHz = 1e9 / Math.max(1, now - lastLoopNanos);
                lastLoopNanos = now;

                if (gamepad1.back && !lastBack) {
                    tracker.reset();
                }
                lastBack = gamepad1.back;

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
                telemetry.addData("Turret Angle", turret.getDegrees());
                telemetry.addData("Motor Power", turret.getPower());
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
}
