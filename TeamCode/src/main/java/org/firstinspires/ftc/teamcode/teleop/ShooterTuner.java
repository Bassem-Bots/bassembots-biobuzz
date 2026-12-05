package org.firstinspires.ftc.teamcode.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.IntakeShooter;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.ShooterMath;

/**
 * Flywheel velocity PIDF tuning for both flywheel motors. Open
 * http://192.168.43.1:8080/dash, then:
 *   Configuration tab - edit ShooterConfig (kP, kI, kD, kF, DEFAULT_SHOOT_RPM) live
 *   Graph             - plot "target" and "velocity" (and "velocity 2")
 *
 * Tune kF first (velocity ~ target with kP/kI/kD = 0), then kP, then kI/kD if needed.
 * Values reset on restart, so copy the final numbers into ShooterConfig.
 *
 * Gamepad 1:
 *   A / B            flywheel on / off
 *   dpad left/right  select value (TARGET rpm, kP, kI, kD, kF)
 *   dpad up/down     raise / lower the selected value
 *   X                cycle step size (x0.1, x1, x10)
 *   Right bumper     feed (intake + transfer). Switches the flywheel on.
 *   Left bumper      reverse intake + transfer
 *   Right trigger    intake only
 * Edits are written into ShooterConfig, so Dashboard still shows them.
 */
@TeleOp(name = "Shooter Tuner", group = "Tuning")
public class ShooterTuner extends LinearOpMode {

    private static final String[] NAMES = {"DEFAULT_SHOOT_RPM", "kP", "kI", "kD", "kF"};
    private static final double[] BASE_STEPS = {100, 0.5, 0.5, 0.05, 0.5};
    private static final double[] MULTIPLIERS = {0.1, 1, 10};

    private static double get(int i) {
        switch (i) {
            case 0: return ShooterConfig.DEFAULT_SHOOT_RPM;
            case 1: return ShooterConfig.kP;
            case 2: return ShooterConfig.kI;
            case 3: return ShooterConfig.kD;
            default: return ShooterConfig.kF;
        }
    }

    private static void set(int i, double v) {
        v = Math.max(0, v);
        switch (i) {
            case 0: ShooterConfig.DEFAULT_SHOOT_RPM = v; break;
            case 1: ShooterConfig.kP = v; break;
            case 2: ShooterConfig.kI = v; break;
            case 3: ShooterConfig.kD = v; break;
            default: ShooterConfig.kF = v; break;
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        RobotHardware robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();
        Flywheel flywheel = new Flywheel(robot.shooterMotor, robot.shooterMotor2);
        IntakeShooter shooter = new IntakeShooter(flywheel, robot.intakeMotor, robot.transferMotor);

        int selected = 1;
        int multiplierIndex = 1;
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false, prevX = false;

        waitForStart();

        try {
            while (opModeIsActive()) {
                robot.clearBulkCache();

                if (gamepad1.a) flywheel.setOn(true);
                if (gamepad1.b) flywheel.setOn(false);

                if (gamepad1.dpad_right && !prevRight) selected = (selected + 1) % NAMES.length;
                if (gamepad1.dpad_left && !prevLeft) selected = (selected + NAMES.length - 1) % NAMES.length;
                if (gamepad1.x && !prevX) multiplierIndex = (multiplierIndex + 1) % MULTIPLIERS.length;
                double step = BASE_STEPS[selected] * MULTIPLIERS[multiplierIndex];
                if (gamepad1.dpad_up && !prevUp) set(selected, get(selected) + step);
                if (gamepad1.dpad_down && !prevDown) set(selected, get(selected) - step);
                prevUp = gamepad1.dpad_up;
                prevDown = gamepad1.dpad_down;
                prevLeft = gamepad1.dpad_left;
                prevRight = gamepad1.dpad_right;
                prevX = gamepad1.x;

                flywheel.setTargetRpm(ShooterConfig.DEFAULT_SHOOT_RPM);
                shooter.update(gamepad1.right_trigger > 0.5, gamepad1.right_bumper, gamepad1.left_bumper);

                // The speed the hub is asked for. It climbs to the target after switching
                // on (ShooterConfig.SPINUP_RPM_PER_SEC), so the graph shows that ramp.
                double target = ShooterMath.rpmToTicksPerSec(flywheel.getCommandedRpm());
                double velocity = ShooterMath.rpmToTicksPerSec(flywheel.getRpm());
                double velocity2 = ShooterMath.rpmToTicksPerSec(flywheel.getRpm2());
                PIDFCoefficients applied = flywheel.getHubPidf();

                telemetry.addData("selected", "%s = %.3f (step %.3f)", NAMES[selected], get(selected), step);
                telemetry.addData("target", target);
                telemetry.addData("velocity", velocity);
                telemetry.addData("velocity 2", velocity2);
                telemetry.addData("error", target - velocity);
                telemetry.addData("error 2", target - velocity2);
                telemetry.addData("config kP/kI/kD/kF", "%.2f / %.2f / %.2f / %.2f",
                        ShooterConfig.kP, ShooterConfig.kI, ShooterConfig.kD, ShooterConfig.kF);
                telemetry.addData("hub    kP/kI/kD/kF", "%.2f / %.2f / %.2f / %.2f",
                        applied.p, applied.i, applied.d, applied.f);
                flywheel.addTelemetry(telemetry);
                telemetry.update();
            }
        } finally {
            shooter.stop();
        }
    }
}
