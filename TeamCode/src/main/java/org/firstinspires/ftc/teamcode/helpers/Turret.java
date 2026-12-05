package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.TurretConfig;

public class Turret {

    private final DcMotorEx motor;
    private final int startingPosition;

    private double power = 0;

    /** @param motor the turret motor, or null when the turret is disabled (it then does nothing) */
    public Turret(DcMotorEx motor) {
        this.motor = motor;
        this.startingPosition = motor == null ? 0 : motor.getCurrentPosition();
    }

    public boolean isEnabled() {
        return motor != null;
    }

    /** Manual control. input is a joystick value from -1 to 1. */
    public void manual(double input) {
        if (motor == null) {
            return;
        }
        setPower(input * TurretConfig.MANUAL_POWER_SCALE * TurretConfig.POWER_SIGN);
    }

    /**
     * Turns toward an angle at a fixed power and stops inside the tolerance. Call
     * every loop. The angle is in degrees from where the turret started, and is
     * kept inside the soft limits.
     */
    public void holdAngle(double targetDeg) {
        if (motor == null) {
            return;
        }
        double target = Range.clip(targetDeg, TurretConfig.MIN_LIMIT_DEG, TurretConfig.MAX_LIMIT_DEG);
        double angle = getDegrees();

        double error = target - angle;

        if (Math.abs(error) <= TurretConfig.TOLERANCE_DEG) {
            setPower(0);
            return;
        }

        setPower(Math.signum(error) * TurretConfig.TRACK_POWER);
    }

    public void stop() {
        if (motor == null) {
            return;
        }
        setPower(0);
    }

    /** Positive power must increase the turret angle. Stops at the soft limits. */
    private void setPower(double commanded) {
        double degrees = getDegrees();
        if (degrees >= TurretConfig.MAX_LIMIT_DEG && commanded > 0) {
            commanded = 0;
        } else if (degrees <= TurretConfig.MIN_LIMIT_DEG && commanded < 0) {
            commanded = 0;
        }
        power = Range.clip(commanded, -TurretConfig.MAX_POWER, TurretConfig.MAX_POWER);
        motor.setPower(power);
    }

    public double getDegrees() {
        if (motor == null) {
            return 0;
        }
        return (motor.getCurrentPosition() - startingPosition) / TurretConfig.TICKS_PER_DEGREE;
    }

    public int getTicks() {
        if (motor == null) {
            return 0;
        }
        return motor.getCurrentPosition() - startingPosition;
    }

    public double getPower() {
        return power;
    }
}
