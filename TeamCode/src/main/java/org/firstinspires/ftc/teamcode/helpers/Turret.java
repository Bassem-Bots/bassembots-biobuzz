package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.robotcore.hardware.DcMotorEx;

public class Turret {

    private final DcMotorEx motor;
    private final int startingPosition;

    private double power = 0;

    public Turret(DcMotorEx motor) {
        this.motor = motor;
        this.startingPosition = motor.getCurrentPosition();
    }

    /**
     * Manual control with soft limits.
     *
     * @param input - joystick value from -1 to 1
     */
    public void manual(double input) {
        applyCommanded(input * TurretConfig.MANUAL_POWER_SCALE * TurretConfig.POWER_SIGN);
    }

    /**
     * Drives the turret to an angle and holds it there, using the motor encoder.
     * Call every loop.
     *
     * @param targetDeg          turret angle to hold, in degrees from the initialized
     *                           center. Angles outside the soft limits are moved a full
     *                           turn if that fits, otherwise held at the nearer limit.
     * @param targetVelDegPerSec how fast the target angle is moving (0 for a fixed
     *                           target). Lets the turret keep up with a spinning robot
     *                           without waiting for an error to build up.
     */
    public void holdAngle(double targetDeg, double targetVelDegPerSec) {
        double degrees = getDegrees();
        // Aim for a little inside the soft limits so overshoot does not land past them
        double target = TurretMath.wrapIntoLimits(
                targetDeg, degrees,
                TurretConfig.MIN_LIMIT_DEG + TurretConfig.LIMIT_MARGIN_DEG,
                TurretConfig.MAX_LIMIT_DEG - TurretConfig.LIMIT_MARGIN_DEG);

        // If the real target is out of reach the turret is parked at a limit, which
        // is not moving: feedforward here would push it through or off the limit.
        double targetVel = TurretMath.sameDirection(target, targetDeg) ? targetVelDegPerSec : 0;

        applyCommanded(TurretMath.holdPower(
                target - degrees, getVelocityDegPerSec(), targetVel));
    }

    public void stop() {
        applyCommanded(0);
    }

    /**
     * @param commanded motor power. Positive must increase turret degrees: the soft
     *                  limits and holdAngle both rely on it.
     */
    private void applyCommanded(double commanded) {
        double degrees = getDegrees();

        if (degrees >= TurretConfig.MAX_LIMIT_DEG && commanded > 0) {
            commanded = 0;
        } else if (degrees <= TurretConfig.MIN_LIMIT_DEG && commanded < 0) {
            commanded = 0;
        }

        power = commanded;
        motor.setPower(commanded);
    }

    public double getDegrees() {
        return (motor.getCurrentPosition() - startingPosition) / TurretConfig.TICKS_PER_DEGREE;
    }

    public double getVelocityDegPerSec() {
        return motor.getVelocity() / TurretConfig.TICKS_PER_DEGREE;
    }

    public int getTicks() {
        return motor.getCurrentPosition() - startingPosition;
    }

    public double getPower() {
        return power;
    }
}
