package org.firstinspires.ftc.teamcode.teleop;

import org.firstinspires.ftc.teamcode.config.GoalPoseConfig;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.config.RobotAimConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.helpers.DriveTrain;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotAimer;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.ShooterMath;
import org.firstinspires.ftc.teamcode.helpers.ShooterLogic;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretTracker;

/**
 * Shared TeleOp for both alliances. Holding shoot turns the whole robot to face the
 * AprilTag cluster whose name starts with the alliance name, and the transfer only
 * starts once the robot is locked on (see RobotAimConfig).
 *
 * Gamepad 1:
 *   Left stick          drive / strafe
 *   Right stick X       turn
 *   Right trigger       intake
 *   Left trigger        shoot: turns the robot to face the goal (right stick turn is
 *                       overridden while the goal is in view), starts the flywheel,
 *                       and runs the intake and transfer once locked on. It does NOT
 *                       wait for the flywheel to reach speed, so start the flywheel
 *                       with B first for a full-speed shot. Nothing feeds until locked.
 *   B                   flywheel on / off. It stays spinning between shots.
 *   X                   reverse intake, transfer forward
 *   A                   kicker engage / disengage (toggle)
 *   Dpad left / right   previous / next shooter preset (angle + rpm, ShooterConfig)
 *   Dpad up / down      flywheel speed +/- 100 rpm
 *   Bumpers             turret left / right (gamepad 2 left stick X also works)
 *
 * Gamepad 2:
 *   Left stick X        turret left / right
 *   Dpad left / right   previous / next shooter preset (same as gamepad 1)
 *   Dpad up / down      flywheel speed +/- 100 rpm (same as gamepad 1)
 *
 * While TurretConfig.ENABLED is false the turret does not move: the bumpers do
 * nothing. The camera always runs to aim the robot and measure the distance to the goal.
 * Set RobotAimConfig.ENABLED to false to shoot without aiming or waiting for the lock.
 */
public abstract class AllianceTeleOp extends LinearOpMode {

    private final String alliance;

    private RobotHardware robot;
    private DriveTrain driveTrain;
    private Turret turret;
    private Flywheel flywheel;
    private IntakeShooter intakeShooter;
    // Driver's dpad adjustment to the flywheel speed, in rpm
    private double rpmTrim = 0;
    private int presetIndex = 0;
    private TurretTracker tracker;
    private final RobotAimer aimer = new RobotAimer();

    private boolean lastUp, lastDown, lastLeft, lastRight, lastB, lastA;
    private boolean kickerEngaged = false;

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
        flywheel = new Flywheel(robot.shooterMotor, robot.shooterMotor2);
        intakeShooter = new IntakeShooter(
                flywheel,
                robot.intakeMotor,
                robot.transferMotor
        );

        tracker = new TurretTracker(hardwareMap, turret, alliance);
        if (GoalPoseConfig.APPLY_TELEOP_START_POSE) {
            tracker.setStartPose(
                    GoalPoseConfig.startX(alliance),
                    GoalPoseConfig.startY(alliance),
                    GoalPoseConfig.startHeadingDeg(alliance));
        }

        telemetry.addLine("BIOBUZZ " + alliance + " TeleOp initialized");
        telemetry.addLine(RobotAimConfig.ENABLED
                ? "Shoot turns the robot to the goal and feeds once locked"
                : "Robot aim OFF (RobotAimConfig.ENABLED): shoot feeds at once");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                updateButtons();

                // The camera and heading are read every loop; the turret is left alone
                tracker.update(false);

                boolean shootHeld = gamepad1.left_trigger_pressed;
                aimer.update(
                        shootHeld && RobotAimConfig.ENABLED,
                        tracker.hasAim(),
                        tracker.getMsSinceSeen(),
                        tracker.hasAim() ? tracker.getAimErrorDeg() : 0,
                        System.nanoTime());

                // While lining up, the robot turns itself. The driver keeps the translation.
                driveTrain.drive(
                        -gamepad1.left_stick_y,
                        gamepad1.left_stick_x,
                        aimer.isTurning() ? aimer.getTurn() : gamepad1.right_stick_x
                );

                double turretInput = Range.clip(
                        (gamepad1.right_bumper ? 1 : 0)
                                - (gamepad1.left_bumper ? 1 : 0)
                                + gamepad2.left_stick_x,
                        -1, 1);
                turret.manual(turretInput);

                // Right trigger = intake only. Left trigger = shoot, once locked on.
                intakeShooter.update(
                        gamepad1.right_trigger_pressed,
                        shootHeld,
                        aimer.isReadyToFeed(),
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
        boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
        boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
        if (up && !lastUp) {
            rpmTrim += ShooterConfig.RPM_STEP;
        }
        if (down && !lastDown) {
            rpmTrim -= ShooterConfig.RPM_STEP;
        }
        boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
        boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
        int step = (right && !lastRight ? 1 : 0) - (left && !lastLeft ? 1 : 0);
        if (step != 0) {
            int next = ShooterMath.stepPreset(presetIndex, step);
            if (next != presetIndex) {
                presetIndex = next;
                rpmTrim = 0;
            }
        }
        flywheel.setTargetRpm(ShooterMath.targetRpm(
                hasShootRange(), shootRangeIn(), rpmTrim,
                ShooterMath.presetRpm(presetIndex)));

        lastB = gamepad1.b;
        lastA = gamepad1.a;
        lastUp = up;
        lastDown = down;
        lastLeft = left;
        lastRight = right;
    }

    private boolean useOdometryRange() {
        return GoalPoseConfig.USE_ODOMETRY_RANGE && tracker.hasPose();
    }

    private boolean hasShootRange() {
        return useOdometryRange() || tracker.hasRange();
    }

    // Distance to the goal in inches: from the field position when that is on and the
    // Pinpoint works, otherwise from the camera
    private double shootRangeIn() {
        if (useOdometryRange()) {
            return ShooterMath.distanceIn(
                    tracker.getPoseXIn(), tracker.getPoseYIn(),
                    GoalPoseConfig.goalX(alliance), GoalPoseConfig.goalY(alliance));
        }
        return tracker.getRangeIn();
    }

    // The intake servos run alongside the intake motor, same as in autonomous.
    private void updateIntakeServos() {
        double power = ShooterLogic.intakePower(intakeShooter.getState());
        robot.left_intake.setPower(power);
        robot.right_intake.setPower(power);
    }

    private void addTelemetry() {
        telemetry.addData("Alliance", alliance);
        if (!TurretConfig.ENABLED) {
            telemetry.addData("Turret", "DISABLED");
        }
        if (!RobotAimConfig.ENABLED) {
            telemetry.addData("Robot aim", "OFF");
        } else if (tracker.hasAim()) {
            telemetry.addData("Robot aim", "%s (error %.1f deg)",
                    aimer.getState(), tracker.getAimErrorDeg());
        } else {
            telemetry.addData("Robot aim", "%s (no goal tag seen yet)", aimer.getState());
        }
        flywheel.addTelemetry(telemetry);
        telemetry.addData("Preset (dpad left/right)", "%d of %d: %.0f deg, %.0f rpm",
                presetIndex + 1, ShooterConfig.PRESET_RPMS.length,
                presetIndex < ShooterConfig.PRESET_ANGLES_DEG.length
                        ? ShooterConfig.PRESET_ANGLES_DEG[presetIndex] : 0,
                ShooterMath.presetRpm(presetIndex));
        telemetry.addData("Speed trim (dpad up/down)", "%+.0f rpm", rpmTrim);
        telemetry.addData("Target rpm", "%.0f", flywheel.getTargetRpm());
        telemetry.addData("Speed from", ShooterConfig.USE_RANGE_FOR_SPEED && hasShootRange()
                ? "distance table" : "preset");
        telemetry.addData("Range to goal", hasShootRange()
                ? String.format("%.0f in (%s)", shootRangeIn(),
                        useOdometryRange() ? "field position" : "camera")
                : "no tag seen yet");
        telemetry.addData("Intake / feeder", intakeShooter.getState());
        telemetry.addData("Kicker (A)", robot.kicker == null
                ? "KICKER NOT FOUND: no servo named \"" + HardwareConfig.KICKER_SERVO
                        + "\" in the robot configuration"
                : kickerEngaged ? "ENGAGED" : "off");
        tracker.addTelemetry(telemetry);

        if (TurretConfig.ENABLED) {
            telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
            telemetry.addData("Turret Power", "%.4f", turret.getPower());
        }
        telemetry.update();
    }
}
