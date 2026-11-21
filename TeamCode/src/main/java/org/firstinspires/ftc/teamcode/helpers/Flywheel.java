package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * The shooter flywheel, held at a chosen speed.
 *
 * The hub measures the motor's speed with its encoder and adjusts the power many
 * times a second to hold the target (velocity PIDF). That is what makes a shot
 * the same on a low battery as on a full one, and what brings the wheel back up
 * to speed after a ball slows it down.
 *
 * Switch it on once and leave it spinning: restarting from rest for every shot is
 * what drags the battery down. All speeds are MOTOR rpm.
 */
public class Flywheel {

    private final DcMotorEx motor;

    private boolean on = false;
    private boolean fault = false;
    private double targetRpm = ShooterConfig.DEFAULT_SHOOT_RPM;
    private double commandRpm = 0;
    private double measuredRpm = 0;

    private long lastUpdateNanos = 0;
    private long commandedSinceNanos = 0;
    private long inToleranceSinceNanos = 0;
    private long atTargetSinceNanos = 0;
    private boolean ready = false;

    public Flywheel(DcMotorEx motor) {
        this.motor = motor;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // Coast, don't brake: the wheel keeps its speed between shots and stopping
        // does not jolt the mechanism
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        applyPidf();
    }

    /** Sends the gains in ShooterConfig to the hub. Call again after changing them. */
    public void applyPidf() {
        motor.setVelocityPIDFCoefficients(
                ShooterConfig.SHOOTER_KP,
                ShooterConfig.SHOOTER_KI,
                ShooterConfig.SHOOTER_KD,
                ShooterConfig.SHOOTER_KF);
    }

    /** Switching on also clears a "no speed reading" fault so it can be retried. */
    public void setOn(boolean on) {
        if (on && !this.on) {
            fault = false;
        }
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

        // No encoder signal: speed control would run the motor flat out. Stop instead.
        if (commandRpm < 500) {
            commandedSinceNanos = 0;
        } else if (commandedSinceNanos == 0) {
            commandedSinceNanos = now;
        }
        double secondsCommanded =
                commandedSinceNanos == 0 ? 0 : (now - commandedSinceNanos) / 1e9;
        if (ShooterMath.noSpeedReading(commandRpm, measuredRpm, secondsCommanded)) {
            fault = true;
            on = false;
            commandRpm = 0;
            commandedSinceNanos = 0;
        }

        motor.setVelocity(ShooterMath.rpmToTicksPerSec(commandRpm));

        // Ready = fully ramped, and the measured speed has stayed on target for a moment
        boolean atTarget = on && commandRpm == targetRpm;
        if (!atTarget) {
            atTargetSinceNanos = 0;
        } else if (atTargetSinceNanos == 0) {
            atTargetSinceNanos = now;
        }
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

    /** Measured motor speed. */
    public double getRpm() {
        return measuredRpm;
    }

    /** True when the wheel is at the target speed and a ball may be fed. */
    public boolean isReady() {
        return ready;
    }

    /** True if the flywheel was switched off because no speed could be measured. */
    public boolean hasFault() {
        return fault;
    }

    public void stop() {
        on = false;
        commandRpm = 0;
        ready = false;
        motor.setVelocity(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        String status;
        if (fault) {
            status = "STOPPED";
        } else if (!on) {
            status = "OFF";
        } else if (ready) {
            status = "READY";
        } else if (commandRpm < targetRpm) {
            status = "SPINNING UP";
        } else {
            status = "RECOVERING";
        }
        telemetry.addData("Flywheel", "%s  %.0f of %.0f rpm", status, measuredRpm, targetRpm);

        if (fault) {
            telemetry.addLine("NO SPEED READING: check the shooter encoder cable is in the"
                    + " same port as the motor. Switch the flywheel on again to retry.");
        } else if (on && !ready && atTargetSinceNanos != 0
                && (System.nanoTime() - atTargetSinceNanos) / 1e9 > 2.0) {
            telemetry.addLine(measuredRpm < targetRpm
                    ? "Below target: lower the RPM or change the battery"
                    : "Above target: speed is not settling, lower kP in Shooter Tuner");
        }
    }
}
