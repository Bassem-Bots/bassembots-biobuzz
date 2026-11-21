package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * The shooter flywheel, held at a chosen speed.
 *
 * Normal mode (speed control): the hub measures the motor's speed with its encoder
 * and adjusts the power many times a second to hold the target (velocity PIDF).
 * That is what makes a shot the same on a low battery as on a full one, and what
 * brings the wheel back up to speed after a ball slows it down.
 *
 * Fallback mode (no speed control): if no speed can be measured, because the
 * encoder cable is out, in the wrong port or counting backwards, the flywheel runs
 * on plain power corrected for battery voltage so the robot can still shoot. It
 * stays in this mode until the opmode is restarted or retrySpeedControl() is called.
 *
 * Switch it on once and leave it spinning: restarting from rest for every shot is
 * what drags the battery down. All speeds are MOTOR rpm.
 */
public class Flywheel {

    private static final long VOLTAGE_READ_GAP_NANOS = 250_000_000L;

    private final DcMotorEx motor;
    private final VoltageSensor battery;

    private boolean on = false;
    private boolean openLoop = false;
    private double targetRpm = ShooterConfig.DEFAULT_SHOOT_RPM;
    private double commandRpm = 0;
    private double measuredRpm = 0;
    private double power = 0;
    private double batteryVolts = ShooterConfig.NOMINAL_BATTERY_VOLTS;

    private long lastUpdateNanos = 0;
    private long lastVoltageReadNanos = 0;
    private long commandedSinceNanos = 0;
    private long inToleranceSinceNanos = 0;
    private long atTargetSinceNanos = 0;
    private boolean ready = false;

    /**
     * @param battery used only in fallback mode; may be null (12 V is then assumed)
     */
    public Flywheel(DcMotorEx motor, VoltageSensor battery) {
        this.motor = motor;
        this.battery = battery;
        // Coast, don't brake: the wheel keeps its speed between shots and stopping
        // does not jolt the mechanism
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPidf();
    }

    /** Sends the gains in ShooterConfig to the hub. Call again after changing them. */
    public void applyPidf() {
        if (openLoop) {
            return;
        }
        motor.setVelocityPIDFCoefficients(
                ShooterConfig.SHOOTER_KP,
                ShooterConfig.SHOOTER_KI,
                ShooterConfig.SHOOTER_KD,
                ShooterConfig.SHOOTER_KF);
    }

    public void setOn(boolean on) {
        this.on = on;
    }

    public boolean isOn() {
        return on;
    }

    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, ShooterConfig.MIN_SHOOT_RPM, ShooterConfig.MAX_SHOOT_RPM);
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    /** Call every loop. */
    public void update() {
        long now = System.nanoTime();
        double dt = lastUpdateNanos == 0 ? 0 : (now - lastUpdateNanos) / 1e9;
        lastUpdateNanos = now;

        measuredRpm = ShooterMath.ticksPerSecToRpm(motor.getVelocity());

        // Ramp up gently, drop at once
        commandRpm = on ? ShooterMath.rampToward(commandRpm, targetRpm, dt) : 0;

        boolean atTarget = on && commandRpm == targetRpm;
        if (!atTarget) {
            atTargetSinceNanos = 0;
        } else if (atTargetSinceNanos == 0) {
            atTargetSinceNanos = now;
        }

        if (!openLoop) {
            // Told to spin for a while but nothing measured: speed control cannot
            // work and would run the motor flat out. Carry on with plain power.
            if (commandRpm < 500) {
                commandedSinceNanos = 0;
            } else if (commandedSinceNanos == 0) {
                commandedSinceNanos = now;
            }
            double secondsCommanded =
                    commandedSinceNanos == 0 ? 0 : (now - commandedSinceNanos) / 1e9;
            if (ShooterMath.noSpeedReading(commandRpm, measuredRpm, secondsCommanded)) {
                openLoop = true;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                atTargetSinceNanos = atTarget ? now : 0;
            }
        }

        if (openLoop) {
            updateOpenLoop(now, atTarget);
        } else {
            updateSpeedControl(now, atTarget);
        }
    }

    private void updateSpeedControl(long now, boolean atTarget) {
        motor.setVelocity(ShooterMath.rpmToTicksPerSec(commandRpm));

        // Ready = fully ramped, and the measured speed has stayed on target for a moment
        if (atTarget && ShooterMath.withinTolerance(targetRpm, measuredRpm)) {
            if (inToleranceSinceNanos == 0) {
                inToleranceSinceNanos = now;
            }
            ready = (now - inToleranceSinceNanos) / 1e9 >= ShooterConfig.READY_HOLD_SEC;
        } else {
            inToleranceSinceNanos = 0;
            ready = false;
        }
    }

    private void updateOpenLoop(long now, boolean atTarget) {
        // The battery reading is a slow hub command, so only take it a few times a second
        if (battery != null && now - lastVoltageReadNanos > VOLTAGE_READ_GAP_NANOS) {
            batteryVolts = battery.getVoltage();
            lastVoltageReadNanos = now;
        }
        power = ShooterMath.openLoopPower(commandRpm, batteryVolts);
        motor.setPower(power);

        // Nothing to measure, so allow feeding a fixed time after reaching full command
        ready = atTarget
                && (now - atTargetSinceNanos) / 1e9 >= ShooterConfig.OPEN_LOOP_READY_SEC;
    }

    /**
     * Goes back to speed control, for use after fixing the encoder cable. If there is
     * still no speed reading the flywheel drops to plain power again after a moment.
     */
    public void retrySpeedControl() {
        openLoop = false;
        commandedSinceNanos = 0;
        inToleranceSinceNanos = 0;
        ready = false;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPidf();
    }

    /** Measured motor speed. Meaningless (about 0) when there is no speed reading. */
    public double getRpm() {
        return measuredRpm;
    }

    /** True when a ball may be fed. */
    public boolean isReady() {
        return ready;
    }

    /** True if no speed can be measured and the flywheel is running on plain power. */
    public boolean hasFault() {
        return openLoop;
    }

    public void stop() {
        on = false;
        commandRpm = 0;
        ready = false;
        if (openLoop) {
            motor.setPower(0);
        } else {
            motor.setVelocity(0);
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        String status;
        if (!on) {
            status = "OFF";
        } else if (ready) {
            status = "READY";
        } else if (commandRpm < targetRpm) {
            status = "SPINNING UP";
        } else {
            status = openLoop ? "WAITING" : "RECOVERING";
        }

        if (openLoop) {
            telemetry.addData("Flywheel", "%s  NO SPEED CONTROL, power %.2f for %.0f rpm, battery %.1f V",
                    status, power, targetRpm, batteryVolts);
            telemetry.addLine("NO SPEED READING from the flywheel: running on plain power."
                    + " Check the shooter encoder cable is in the same numbered port as"
                    + " the motor, then restart the opmode.");
            return;
        }

        telemetry.addData("Flywheel", "%s  %.0f of %.0f rpm", status, measuredRpm, targetRpm);
        if (on && !ready && atTargetSinceNanos != 0
                && (System.nanoTime() - atTargetSinceNanos) / 1e9 > 2.0) {
            telemetry.addLine(measuredRpm < targetRpm
                    ? "Below target: lower the RPM or change the battery"
                    : "Above target: speed is not settling, lower kP in Shooter Tuner");
        }
    }
}
