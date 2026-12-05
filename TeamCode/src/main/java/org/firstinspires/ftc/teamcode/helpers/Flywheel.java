package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * The shooter flywheel, held at the target speed by the hub's velocity PIDF
 * (ShooterConfig kP, kI, kD, kF). All speeds are MOTOR rpm.
 *
 * Two motors drive the wheel and each needs its own encoder cable: both are given
 * the same target speed and PIDF. The speed shown and used for READY is the first
 * motor's.
 *
 * Switch it on once and leave it spinning between shots.
 *
 * Soft start: switching it on does not ask for the full speed at once. The speed
 * asked for climbs to the target at ShooterConfig.SPINUP_RPM_PER_SEC, so the belt
 * is not hit with full power from a standstill.
 */
public class Flywheel {

    private final DcMotorEx motor;
    private final DcMotorEx motor2;

    private boolean on = false;
    private double targetRpm = ShooterConfig.DEFAULT_SHOOT_RPM;
    private double measuredRpm = 0;
    private double measuredRpm2 = 0;
    // The speed the motors are being asked for right now (climbs to targetRpm)
    private double commandedRpm = 0;
    private long lastUpdateNanos = 0;
    private double lastP = Double.NaN, lastI = Double.NaN, lastD = Double.NaN, lastF = Double.NaN;

    public Flywheel(DcMotorEx motor, DcMotorEx motor2) {
        this.motor = motor;
        this.motor2 = motor2;
        for (DcMotorEx m : new DcMotorEx[]{motor, motor2}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
        applyPidf();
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

    /** The speed the motors are being asked for right now: below the target while spinning up. */
    public double getCommandedRpm() {
        return on ? commandedRpm : 0;
    }

    /** Call every loop. */
    public void update() {
        applyPidf();
        measuredRpm = ShooterMath.ticksPerSecToRpm(motor.getVelocity());
        measuredRpm2 = ShooterMath.ticksPerSecToRpm(motor2.getVelocity());

        long now = System.nanoTime();
        // A stalled loop must not turn into one big jump, so count at most 0.1 s
        double dtSec = lastUpdateNanos == 0 ? 0 : Math.min((now - lastUpdateNanos) / 1e9, 0.1);
        lastUpdateNanos = now;
        if (on) {
            commandedRpm = ShooterMath.rampRpm(
                    commandedRpm, targetRpm, ShooterConfig.SPINUP_RPM_PER_SEC * dtSec);
        } else {
            // Follow the coasting wheel, so switching back on resumes from its real speed
            commandedRpm = Math.max(0, measuredRpm);
        }
        double ticksPerSec = on ? ShooterMath.rpmToTicksPerSec(commandedRpm) : 0;
        motor.setVelocity(ticksPerSec);
        motor2.setVelocity(ticksPerSec);
    }

    /** Sends the PIDF from ShooterConfig to both motors when it has changed (live tuning). */
    public void applyPidf() {
        if (ShooterConfig.kP == lastP && ShooterConfig.kI == lastI
                && ShooterConfig.kD == lastD && ShooterConfig.kF == lastF) {
            return;
        }
        lastP = ShooterConfig.kP;
        lastI = ShooterConfig.kI;
        lastD = ShooterConfig.kD;
        lastF = ShooterConfig.kF;
        PIDFCoefficients pidf = new PIDFCoefficients(lastP, lastI, lastD, lastF);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        motor2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
    }

    /** The PIDF the hub is actually using for the first motor (read back from the hub). */
    public PIDFCoefficients getHubPidf() {
        return motor.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public double getRpm() {
        return measuredRpm;
    }

    public double getRpm2() {
        return measuredRpm2;
    }

    /** True when the flywheel is on and its speed is close to the target. */
    public boolean isReady() {
        return on && Math.abs(targetRpm - measuredRpm) <= ShooterConfig.READY_TOLERANCE_RPM;
    }

    /** Raw encoder count. Turn the wheel by hand: if this does not change, there is no encoder signal. */
    public int getEncoderCount() {
        return motor.getCurrentPosition();
    }

    public void stop() {
        on = false;
        commandedRpm = 0;
        motor.setVelocity(0);
        motor2.setVelocity(0);
    }

    public void addTelemetry(Telemetry telemetry) {
        String status = !on ? "OFF"
                : isReady() ? "READY"
                : commandedRpm < targetRpm ? "SPINNING UP"
                : "NOT AT SPEED";
        telemetry.addData("Flywheel", "%s  %.0f of %.0f motor rpm (wheel %.0f rpm)",
                status, measuredRpm, targetRpm, measuredRpm * ShooterConfig.FLYWHEEL_GEAR_UP);
        telemetry.addData("Flywheel motor 2", "%.0f motor rpm", measuredRpm2);
    }
}
