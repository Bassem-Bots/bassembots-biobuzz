package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.config.DriverConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.TurretVision;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;

/**
 * Shooter tuner. The turret and drive do NOT move. Use it to tune the flywheel
 * speed control and to find the speed that scores from each distance.
 *
 * Gamepad 1:
 *   B                  flywheel on / off
 *   Dpad up / down     target speed +/- 100 rpm
 *   Hold RT            feed (intake + transfer), only while the flywheel is READY
 *   Hold LT            intake only
 *   Y / A              kP +/- 0.2
 *   RB / LB            kF +/- 0.2
 *   X                  try speed control again (after fixing the encoder cable)
 *
 * How to tune (values reset on restart, so copy the final numbers into ShooterConfig):
 *   1. Press B. The measured rpm should climb to the target and READY should show.
 *      "NO SPEED READING" means the encoder cable is out, in the wrong port or backwards.
 *      The wheel keeps turning on plain power so you can still shoot, but nothing here
 *      can be tuned until the cable is fixed. Fix it, then press X.
 *      "Measured speed" shows the raw reading: 0 = no signal, negative = backwards.
 *   2. Measured rpm sits below the target: raise kF. Sits above: lower kF.
 *   3. Feed a ball. Slow to get back to READY: raise kP. Speed hunts up and down: lower kP.
 *   4. Watch "Lowest battery". If it still drops below 10 V at start, lower
 *      SPINUP_RPM_PER_SEC in ShooterConfig.
 *   For the distance table: aim the camera at the goal tags by hand, shoot, adjust the
 *   target until it scores, and write down "Range to tag" and the target rpm.
 */
@TeleOp(name = "Shooter Tuner", group = "Linear Opmode")
public class ShooterTuner extends LinearOpMode {

    private boolean lastB, lastUp, lastDown, lastY, lastA, lastRb, lastLb, lastX;

    @Override
    public void runOpMode() throws InterruptedException {
        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();
        Flywheel flywheel = new Flywheel(robot.shooterMotor, battery);
        TurretVision vision = new TurretVision(hardwareMap, DriverConfig.TEST_ALLIANCE);

        double targetRpm = ShooterConfig.DEFAULT_SHOOT_RPM;
        double lowestVolts = Double.MAX_VALUE;
        double secondsToReady = -1;
        long switchedOnNanos = 0;
        double rangeIn = -1;

        telemetry.addLine("Shooter Tuner: B = flywheel on/off, dpad = speed, RT = feed");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                if (gamepad1.b && !lastB) {
                    flywheel.setOn(!flywheel.isOn());
                    if (flywheel.isOn()) {
                        switchedOnNanos = System.nanoTime();
                        secondsToReady = -1;
                        lowestVolts = Double.MAX_VALUE;
                    }
                }
                if (gamepad1.dpad_up && !lastUp) {
                    targetRpm += ShooterConfig.RPM_STEP;
                }
                if (gamepad1.dpad_down && !lastDown) {
                    targetRpm -= ShooterConfig.RPM_STEP;
                }
                boolean gainsChanged = false;
                if (gamepad1.y && !lastY) {
                    ShooterConfig.SHOOTER_KP += 0.2;
                    gainsChanged = true;
                }
                if (gamepad1.a && !lastA) {
                    ShooterConfig.SHOOTER_KP = Math.max(0, ShooterConfig.SHOOTER_KP - 0.2);
                    gainsChanged = true;
                }
                if (gamepad1.right_bumper && !lastRb) {
                    ShooterConfig.SHOOTER_KF += 0.2;
                    gainsChanged = true;
                }
                if (gamepad1.left_bumper && !lastLb) {
                    ShooterConfig.SHOOTER_KF = Math.max(0, ShooterConfig.SHOOTER_KF - 0.2);
                    gainsChanged = true;
                }
                if (gamepad1.x && !lastX) {
                    flywheel.retrySpeedControl();
                }
                lastX = gamepad1.x;
                if (gainsChanged) {
                    flywheel.applyPidf();
                }
                lastB = gamepad1.b;
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;
                lastY = gamepad1.y;
                lastA = gamepad1.a;
                lastRb = gamepad1.right_bumper;
                lastLb = gamepad1.left_bumper;

                flywheel.setTargetRpm(targetRpm);
                targetRpm = flywheel.getTargetRpm();
                flywheel.update();

                if (flywheel.isReady() && secondsToReady < 0 && switchedOnNanos != 0) {
                    secondsToReady = (System.nanoTime() - switchedOnNanos) / 1e9;
                }

                // Feed only when the wheel is at speed: the same rule the match opmodes use
                boolean feeding = gamepad1.right_trigger > DriverConfig.TRIGGER_THRESHOLD
                        && flywheel.isReady();
                boolean intaking = gamepad1.left_trigger > DriverConfig.TRIGGER_THRESHOLD;
                double intakePower = feeding || intaking ? ShooterConfig.INTAKE_POWER : 0;
                robot.intakeMotor.setPower(intakePower);
                robot.left_intake.setPower(intakePower);
                robot.right_intake.setPower(intakePower);
                robot.transferMotor.setPower(feeding ? ShooterConfig.TRANSFER_POWER : 0);

                double volts = battery.getVoltage();
                if (flywheel.isOn()) {
                    lowestVolts = Math.min(lowestVolts, volts);
                }

                vision.configureCameraIfReady();
                AprilTagClusterDetection tag = vision.pollFresh();
                if (tag != null) {
                    rangeIn = tag.ftcPose.range;
                }

                flywheel.addTelemetry(telemetry);
                telemetry.addData("Measured speed", "%.0f rpm (0 = no signal,"
                        + " negative = encoder backwards)", flywheel.getRpm());
                telemetry.addData("Feeder", feeding ? "FEEDING"
                        : gamepad1.right_trigger > DriverConfig.TRIGGER_THRESHOLD
                        ? "WAITING FOR SPEED" : "off");
                telemetry.addData("Battery", "%.1f V", volts);
                telemetry.addData("Lowest battery since switch-on", lowestVolts == Double.MAX_VALUE
                        ? "-" : String.format("%.1f V", lowestVolts));
                telemetry.addData("Seconds to ready", secondsToReady < 0
                        ? "-" : String.format("%.2f", secondsToReady));
                telemetry.addData("kF (RB/LB)", "%.1f", ShooterConfig.SHOOTER_KF);
                telemetry.addData("kP (Y/A)", "%.1f", ShooterConfig.SHOOTER_KP);
                telemetry.addData("Range to tag", rangeIn < 0
                        ? "no tag seen" : String.format("%.0f in", rangeIn));
                telemetry.update();
            }
        } finally {
            flywheel.stop();
            robot.intakeMotor.setPower(0);
            robot.transferMotor.setPower(0);
            robot.left_intake.setPower(0);
            robot.right_intake.setPower(0);
            vision.close();
        }
    }
}
