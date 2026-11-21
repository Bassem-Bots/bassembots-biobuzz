package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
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
    private static final long CURRENT_READ_GAP_NANOS = 100_000_000L;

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
    private int positionWhenCommanded = 0;
    private int encoderCount = 0;
    private int countsWhenTripped = 0;
    private long inToleranceSinceNanos = 0;
    private long atTargetSinceNanos = 0;
    private boolean ready = false;

    private double amps = 0;
    private long lastCurrentReadNanos = 0;
    private long overCurrentSinceNanos = 0;
    // Why the flywheel was switched off to protect the motor, or null if it was not
    private String stopReason = null;
    // Estimate of heat built up in the motor (see ShooterMath.heatAfter)
    private double heat;

    // The heat estimate is kept between opmodes, so stopping and restarting an
    // opmode does not make a hot motor look cold. It cools for the time in between.
    private static double savedHeat = 0;
    private static long savedHeatNanos = 0;

    /**
     * @param battery used only in fallback mode; may be null (12 V is then assumed)
     */
    public Flywheel(DcMotorEx motor, VoltageSensor battery) {
        this.motor = motor;
        this.battery = battery;
        this.heat = savedHeatNanos == 0 ? 0
                : ShooterMath.heatAfter(savedHeat, 0, (System.nanoTime() - savedHeatNanos) / 1e9);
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

    /**
     * Switching on also clears a protection stop, so B restarts the flywheel. If the
     * motor is still too warm (heat estimate above half the limit) it stays off.
     */
    public void setOn(boolean on) {
        if (on && !this.on) {
            if (stopReason != null && isCoolingDown()) {
                return;
            }
            stopReason = null;
            overCurrentSinceNanos = 0;
        }
        this.on = on;
    }

    private boolean isCoolingDown() {
        return ShooterConfig.MOTOR_PROTECTION && heat > ShooterConfig.HEAT_LIMIT * 0.5;
    }

    private void protectStop(String reason) {
        stopReason = reason;
        on = false;
        commandRpm = 0;
        ready = false;
    }

    /**
     * Like setOn(true), but will NOT restart a flywheel that was stopped to protect
     * the motor. Used by the feed trigger, so holding it cannot keep re-starting an
     * overloaded motor.
     */
    public void requestOn() {
        if (stopReason == null) {
            on = true;
        }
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

        // Motor protection: too much current for too long means the wheel is being
        // asked for more than the motor can give. Stop before it cooks.
        if (now - lastCurrentReadNanos > CURRENT_READ_GAP_NANOS) {
            amps = motor.getCurrent(CurrentUnit.AMPS);
            lastCurrentReadNanos = now;
        }
        if (!on || amps <= ShooterConfig.MAX_FLYWHEEL_AMPS) {
            overCurrentSinceNanos = 0;
        } else if (overCurrentSinceNanos == 0) {
            overCurrentSinceNanos = now;
        }
        double secondsOver = overCurrentSinceNanos == 0 ? 0 : (now - overCurrentSinceNanos) / 1e9;

        heat = ShooterMath.heatAfter(heat, amps, dt);
        savedHeat = heat;
        savedHeatNanos = now;

        if (ShooterConfig.MOTOR_PROTECTION && on) {
            if (ShooterMath.overloadTripped(amps, secondsOver)) {
                protectStop(String.format("it drew over %.0f A for %.0f s",
                        ShooterConfig.MAX_FLYWHEEL_AMPS, ShooterConfig.OVERLOAD_SEC));
            } else if (heat >= ShooterConfig.HEAT_LIMIT) {
                protectStop("it has been working too hard for too long");
            }
        }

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
            int position = motor.getCurrentPosition();
            encoderCount = position;
            if (commandRpm < 500) {
                commandedSinceNanos = 0;
            } else if (commandedSinceNanos == 0) {
                commandedSinceNanos = now;
                positionWhenCommanded = position;
            }
            double secondsCommanded =
                    commandedSinceNanos == 0 ? 0 : (now - commandedSinceNanos) / 1e9;
            if (ShooterConfig.MOTOR_PROTECTION && ShooterMath.stalled(
                    commandRpm, position - positionWhenCommanded, secondsCommanded, amps)) {
                // Not turning but drawing current: jammed. Do not keep pushing.
                protectStop(String.format(
                        "it is JAMMED: not turning while drawing %.1f A. Free the wheel", amps));
                commandedSinceNanos = 0;
                atTarget = false;
            } else if (ShooterMath.noSpeedReading(
                    commandRpm, position - positionWhenCommanded, secondsCommanded)) {
                countsWhenTripped = position - positionWhenCommanded;
                openLoop = true;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                atTargetSinceNanos = atTarget ? now : 0;
            }
        }

        if (openLoop) {
            encoderCount = motor.getCurrentPosition();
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

    /** True if the flywheel was switched off to protect the motor. */
    public boolean isOverloaded() {
        return stopReason != null;
    }

    /** Heat estimate as a percentage of the limit at which the flywheel is stopped. */
    public double getHeatPercent() {
        return 100.0 * heat / ShooterConfig.HEAT_LIMIT;
    }

    /**
     * Raw encoder count of the flywheel motor. Turn the wheel by hand with the
     * flywheel off: if this number does not change, the hub is not getting the
     * encoder signal.
     */
    public int getEncoderCount() {
        return encoderCount;
    }

    /** Current drawn by the flywheel motor, in amps. */
    public double getAmps() {
        return amps;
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
        telemetry.addData("Flywheel motor", "%.1f A, heat %.0f%% of limit%s",
                amps, getHeatPercent(),
                ShooterConfig.MOTOR_PROTECTION ? "" : "  PROTECTION IS OFF");
        if (stopReason != null) {
            String next;
            if (isCoolingDown()) {
                double seconds = (heat - ShooterConfig.HEAT_LIMIT * 0.5)
                        / (ShooterConfig.CONTINUOUS_AMPS * ShooterConfig.CONTINUOUS_AMPS);
                next = String.format("Cooling down: B will work again in about %.0f s.", seconds);
            } else {
                next = "Press B to restart.";
            }
            telemetry.addLine("FLYWHEEL STOPPED TO PROTECT THE MOTOR: " + stopReason + ". " + next);
        }

        String status;
        if (stopReason != null) {
            status = "STOPPED (protection)";
        } else if (!on) {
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
            telemetry.addLine(String.format("NO SPEED READING from the flywheel: the encoder"
                    + " counted %d in %.0f s of being told to spin (%s). Running on plain power."
                    + " Check the shooter encoder cable is in the same numbered port as"
                    + " the motor, then restart the opmode.",
                    countsWhenTripped, ShooterConfig.NO_READING_SEC,
                    countsWhenTripped < 0 ? "it is counting BACKWARDS"
                            : "no signal, or the motor did not turn"));
            return;
        }

        telemetry.addData("Flywheel", "%s  %.0f of %.0f motor rpm (wheel %.0f rpm)",
                status, measuredRpm, targetRpm, measuredRpm * ShooterConfig.FLYWHEEL_GEAR_UP);
        if (on && !ready && atTargetSinceNanos != 0
                && (System.nanoTime() - atTargetSinceNanos) / 1e9 > 2.0) {
            telemetry.addLine(measuredRpm < targetRpm
                    ? "Below target: lower the RPM or change the battery"
                    : "Above target: speed is not settling, lower kP in Shooter Tuner");
        }
    }
}
