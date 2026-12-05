package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Flywheel raw test. The simplest possible way to run the flywheel: a fixed power
 * you set by hand. NO speed control, NO ramp, NO protection, NO feeder, nothing
 * else on the robot moves.
 *
 * Use it to find out whether a flywheel problem is in the mechanism or in the code:
 *   - It runs rough, clicks, surges or will not turn HERE  -> mechanical or the motor
 *     (belt skipping or too tight, something rubbing, a damaged motor).
 *   - It runs smoothly here but badly in the main TeleOp  -> the flywheel code.
 *
 * Gamepad 1:
 *   Dpad up / down   power +/- 5%  (starts at 0, up to 100%)
 *   B                stop (power to 0)
 *
 * You are the protection here: watch "Current" and press B if it stays high.
 */
@Disabled
@TeleOp(name = "Flywheel Raw Test", group = "Linear Opmode")
public class FlywheelRawTest extends LinearOpMode {

    private static final double MAX_POWER = 1.0;

    private boolean lastUp, lastDown;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor motor = hardwareMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_MOTOR);
        DcMotor motor2 = hardwareMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_MOTOR_2);
        DcMotor intake = hardwareMap.get(DcMotorEx.class, HardwareConfig.INTAKE_MOTOR);
        DcMotorEx transfer = hardwareMap.get(DcMotorEx.class, HardwareConfig.TRANSFER_MOTOR);
        motor.setDirection(HardwareConfig.SHOOTER_DIRECTION);
        motor2.setDirection(HardwareConfig.SHOOTER_2_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        VoltageSensor battery = hardwareMap.voltageSensor.iterator().next();

        double power = 0;
        double peakAmps = 0;

        telemetry.addLine("Flywheel Raw Test: dpad up/down = power, B = stop");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                if (gamepad1.dpad_up && !lastUp) {
                    power = Math.min(MAX_POWER, power + 0.05);
                }
                if (gamepad1.dpad_down && !lastDown) {
                    power = Math.max(0, power - 0.05);
                }
                if (gamepad1.b) {
                    power = 0;
                }
                lastUp = gamepad1.dpad_up;
                lastDown = gamepad1.dpad_down;

                motor.setPower(1);
                motor2.setPower(2);
                intake.setPower(2);
                transfer.setPower(2);
//
//                double ticksPerSec = motor.getVelocity();
//                double rpm = ticksPerSec * 60.0 / ShooterConfig.SHOOTER_TICKS_PER_REV;
//                double amps = motor.getCurrent(CurrentUnit.AMPS);
//                peakAmps = power == 0 ? 0 : Math.max(peakAmps, amps);

                telemetry.addData("Power (dpad)", "%.0f%%", power * 100);
//                telemetry.addData("Measured speed", "%.0f rpm", rpm);
//                telemetry.addData("Speed if nothing held it back", "%.0f rpm",
//                        power * ShooterConfig.SHOOTER_FREE_RPM);
//                telemetry.addData("Encoder count", motor.getCurrentPosition());
//                telemetry.addData("Current", "%.1f A (highest %.1f A)", amps, peakAmps);
                telemetry.addData("Battery", "%.1f V", battery.getVoltage());
                telemetry.update();

                sleep(20);
            }
        } finally {
            motor.setPower(0);
        }
    }
}
