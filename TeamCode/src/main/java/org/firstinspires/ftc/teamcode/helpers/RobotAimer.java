package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.RobotAimConfig;

/**
 * Turns the whole robot toward the goal and says when it is locked on. No hardware
 * classes in here so it can be unit tested on a laptop (see RobotAimerTest).
 *
 * Call update() every loop. While aiming is requested it gives a turn power for the
 * drivetrain (positive = clockwise, same as DriveTrain.drive). It reports a lock
 * once the robot has stayed lined up for LOCK_DWELL_MS, and keeps the lock until the
 * robot is knocked off by more than UNLOCK_TOLERANCE_DEG or the target is lost for
 * too long. Releasing the request drops the lock.
 */
public class RobotAimer {

    public enum State { OFF, SEARCHING, AIMING, LOCKED }

    private State state = State.OFF;
    private boolean locked = false;
    private long inToleranceSinceNanos = -1;
    private double turn = 0;

    /**
     * @param aimRequested  the shoot trigger is held
     * @param hasTarget     the goal tags have been seen at least once
     * @param msSinceSeen   how long ago the tags were last seen
     * @param errorDeg      angle from where the shooter points to the goal,
     *                      positive = goal is counter-clockwise (to the left)
     */
    public void update(boolean aimRequested, boolean hasTarget, double msSinceSeen,
                       double errorDeg, long nowNanos) {
        turn = 0;

        if (!aimRequested) {
            drop(State.OFF);
            return;
        }

        double maxAgeMs = locked ? RobotAimConfig.LOCK_HOLD_MS : RobotAimConfig.MAX_AIM_AGE_MS;
        if (!hasTarget || msSinceSeen > maxAgeMs
                || Double.isNaN(errorDeg) || Double.isInfinite(errorDeg)) {
            drop(State.SEARCHING);
            return;
        }

        double abs = Math.abs(errorDeg);
        if (locked && abs > RobotAimConfig.UNLOCK_TOLERANCE_DEG) {
            locked = false;
            inToleranceSinceNanos = -1;
        }

        turn = turnPower(errorDeg);

        if (!locked) {
            if (abs <= RobotAimConfig.LOCK_TOLERANCE_DEG) {
                if (inToleranceSinceNanos < 0) {
                    inToleranceSinceNanos = nowNanos;
                }
                if ((nowNanos - inToleranceSinceNanos) / 1e6 >= RobotAimConfig.LOCK_DWELL_MS) {
                    locked = true;
                }
            } else {
                inToleranceSinceNanos = -1;
            }
        }

        state = locked ? State.LOCKED : State.AIMING;
    }

    private void drop(State newState) {
        locked = false;
        inToleranceSinceNanos = -1;
        state = newState;
    }

    /** Turn power that closes the error: zero inside the tolerance, clamped outside. */
    public static double turnPower(double errorDeg) {
        double abs = Math.abs(errorDeg);
        if (abs <= RobotAimConfig.LOCK_TOLERANCE_DEG) {
            return 0;
        }
        double magnitude = Math.max(RobotAimConfig.MIN_TURN_POWER,
                Math.min(RobotAimConfig.MAX_TURN_POWER, RobotAimConfig.KP * abs));
        return RobotAimConfig.TURN_SIGN * Math.signum(errorDeg) * magnitude;
    }

    /** True while the robot should rotate itself instead of following the stick. */
    public boolean isTurning() {
        return state == State.AIMING || state == State.LOCKED;
    }

    /** Turn power for the drivetrain (positive = clockwise). Zero unless isTurning(). */
    public double getTurn() {
        return turn;
    }

    /** True when the transfer may run. Always true while the aim is switched off. */
    public boolean isReadyToFeed() {
        return !RobotAimConfig.ENABLED || locked;
    }

    public State getState() {
        return state;
    }
}
