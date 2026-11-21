package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.DriverConfig;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.helpers.DriveTrain;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.ShooterMath;
import org.firstinspires.ftc.teamcode.helpers.ShooterLogic;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretTracker;

/**
 * Shared TeleOp for both alliances. The turret tracks the AprilTag cluster whose
 * name starts with the alliance name, and falls back to manual control on demand.
 *
 * Gamepad 1:
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Right trigger       intake
 *   Left trigger        shoot: runs the intake, transfer and flywheel together.
 *                       It does NOT wait for the flywheel to reach speed, so
 *                       start the flywheel with B first for a full-speed shot.
 *   B                   flywheel on / off. It stays spinning between shots.
 *   X                   reverse intake / transfer
 *   A                   kicker engage / disengage (toggle)
 *   Dpad up / down      flywheel speed +/- 100 rpm
 *   Y                   toggle turret TRACKING / MANUAL
 *   Bumpers (manual)    turret left / right (gamepad 2 left stick X also works)
 *
 * Gamepad 2 (live tracking tuning, resets on robot restart, copy results into
 * TurretConfig). Tune kP/kD/kS in the "Turret Tuner" opmode first.
 *   Left stick X        turret left / right (manual mode)
 *   Dpad up / down      kP +/-
 *   Dpad left / right   kD -/+
 *   Bumpers             kV -/+ (raise if the turret lags when the robot spins)
 *   Hold A              fine steps
 */
public abstract class AllianceTeleOp extends LinearOpMode {

    private enum TurretMode { TRACKING, MANUAL }

    private final String alliance;

    private RobotHardware robot;
    private DriveTrain driveTrain;
    private Turret turret;
    private Flywheel flywheel;
    private IntakeShooter intakeShooter;
    // Driver's dpad adjustment to the flywheel speed, in rpm
    private double rpmTrim = 0;
    private TurretTracker tracker;

    private TurretMode turretMode = DriverConfig.TURRET_STARTS_IN_TRACKING
            ? TurretMode.TRACKING
            : TurretMode.MANUAL;
    private boolean lastY, lastUp, lastDown, lastB, lastA;
    private boolean kickerEngaged = false;
    private boolean lastUp2, lastDown2, lastLeft2, lastRight2, lastLb2, lastRb2;

    protected AllianceTeleOp(String alliance) {
        this.alliance = alliance;
    }

    @Override
    public void runOpMode() throws InterruptedException {

        robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        driveTrain = new DriveTrain(
                robot.leftFrontDrive,
                robot.rightFrontDrive,
                robot.leftBackDrive,
                robot.rightBackDrive
        );
        turret = new Turret(robot.shooterTurnMotor);
        flywheel = new Flywheel(robot.shooterMotor, hardwareMap.voltageSensor.iterator().next());
        intakeShooter = new IntakeShooter(
                flywheel,
                robot.intakeMotor,
                robot.transferMotor
        );

        tracker = new TurretTracker(hardwareMap, turret, alliance);

        telemetry.addLine("BIOBUZZ " + alliance + " TeleOp initialized");
        telemetry.addLine("Turret starts in " + turretMode + " (Y toggles)");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                updateButtons();

                driveTrain.drive(
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        gamepad1.right_stick_x
                );

                if (turretMode == TurretMode.MANUAL) {
                    double input = Range.clip(
                            (gamepad1.right_bumper ? 1 : 0)
                                    - (gamepad1.left_bumper ? 1 : 0)
                                    + gamepad2.left_stick_x,
                            -1, 1);
                    turret.manual(input);
                } else {
                    tracker.update();
                }

                // Right trigger = intake only. Left trigger = shoot.
                intakeShooter.update(
                        gamepad1.right_trigger > DriverConfig.TRIGGER_THRESHOLD,
                        gamepad1.left_trigger > DriverConfig.TRIGGER_THRESHOLD,
                        gamepad1.x
                );
                updateIntakeServos();

                addTelemetry();
            }
        } finally {
            driveTrain.stop();
            turret.stop();
            intakeShooter.stop();
            robot.left_intake.setPower(0);
            robot.right_intake.setPower(0);
            tracker.close();
        }
    }

    private void updateButtons() {
        if (gamepad1.y && !lastY) {
            if (turretMode == TurretMode.TRACKING) {
                turretMode = TurretMode.MANUAL;
            } else {
                turretMode = TurretMode.TRACKING;
                // Drop the pre-manual aim so the turret does not snap back to it
                tracker.reset();
            }
        }
        if (gamepad1.b && !lastB) {
            flywheel.setOn(!flywheel.isOn());
        }
        if (gamepad1.a && !lastA) {
            kickerEngaged = !kickerEngaged;
            if (robot.kicker != null) {
                robot.kicker.setPosition(kickerEngaged
                        ? ShooterConfig.KICKER_ENGAGED_POS
                        : ShooterConfig.KICKER_OFF_POS);
            }
        }
        if (gamepad1.dpad_up && !lastUp) {
            rpmTrim += ShooterConfig.RPM_STEP;
        }
        if (gamepad1.dpad_down && !lastDown) {
            rpmTrim -= ShooterConfig.RPM_STEP;
        }
        flywheel.setTargetRpm(ShooterMath.targetRpm(
                tracker.hasRange(), tracker.getRangeIn(), rpmTrim));

        lastY = gamepad1.y;
        lastB = gamepad1.b;
        lastA = gamepad1.a;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;

        updateTuning();
    }

    private void updateTuning() {
        double scale = gamepad2.a ? 0.1 : 1.0;

        if (gamepad2.dpad_up && !lastUp2) {
            TurretConfig.kP += 0.001 * scale;
        }
        if (gamepad2.dpad_down && !lastDown2) {
            TurretConfig.kP = Math.max(0, TurretConfig.kP - 0.001 * scale);
        }
        if (gamepad2.dpad_right && !lastRight2) {
            TurretConfig.kD += 0.0005 * scale;
        }
        if (gamepad2.dpad_left && !lastLeft2) {
            TurretConfig.kD = Math.max(0, TurretConfig.kD - 0.0005 * scale);
        }
        if (gamepad2.right_bumper && !lastRb2) {
            TurretConfig.kV += 0.0001 * scale;
        }
        if (gamepad2.left_bumper && !lastLb2) {
            TurretConfig.kV = Math.max(0, TurretConfig.kV - 0.0001 * scale);
        }

        lastUp2 = gamepad2.dpad_up;
        lastDown2 = gamepad2.dpad_down;
        lastLeft2 = gamepad2.dpad_left;
        lastRight2 = gamepad2.dpad_right;
        lastLb2 = gamepad2.left_bumper;
        lastRb2 = gamepad2.right_bumper;
    }

    // The intake servos run alongside the intake motor, same as in autonomous.
    private void updateIntakeServos() {
        double power = ShooterLogic.intakePower(intakeShooter.getState());
        robot.left_intake.setPower(power);
        robot.right_intake.setPower(power);
    }

    private void addTelemetry() {
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Turret Mode (Y)", turretMode);
        flywheel.addTelemetry(telemetry);
        telemetry.addData("Speed trim (dpad up/down)", "%+.0f rpm", rpmTrim);
        telemetry.addData("Speed from", ShooterConfig.USE_RANGE_FOR_SPEED && tracker.hasRange()
                ? "distance table" : "default");
        telemetry.addData("Range to goal", tracker.hasRange()
                ? String.format("%.0f in", tracker.getRangeIn()) : "no tag seen yet");
        telemetry.addData("Intake / feeder", intakeShooter.getState());
        telemetry.addData("Kicker (A)", robot.kicker == null
                ? "KICKER NOT FOUND: no servo named \"" + HardwareConfig.KICKER_SERVO
                        + "\" in the robot configuration"
                : kickerEngaged ? "ENGAGED" : "off");
        tracker.addTelemetry(telemetry);

        telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
        telemetry.addData("Turret Power", "%.4f", turret.getPower());
        telemetry.addData("kP / kD / kV", "%.4f / %.5f / %.5f",
                TurretConfig.kP, TurretConfig.kD, TurretConfig.kV);
        telemetry.update();
    }
}
