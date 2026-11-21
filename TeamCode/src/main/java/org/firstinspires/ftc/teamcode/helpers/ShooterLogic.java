package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Decides what the intake and the transfer (ball feeder) do. No hardware classes in
 * here so it can be unit tested on a laptop (see ShooterLogicTest).
 *
 * The rule that matters: a ball is only fed into the flywheel while the flywheel is
 * at its target speed. After each ball the wheel slows down, the feeder stops, and
 * it starts again once the wheel has recovered. That is what makes the second ball
 * fly the same as the first.
 */
public final class ShooterLogic {

    public enum State { IDLE, INTAKING, WAITING_FOR_SPEED, FEEDING, REVERSING }

    private ShooterLogic() {
    }

    /** Feeding wins over reversing, which wins over intaking. */
    public static State decide(
            boolean feedHeld, boolean reverseHeld, boolean intakeHeld, boolean flywheelReady) {
        if (feedHeld) {
            return flywheelReady ? State.FEEDING : State.WAITING_FOR_SPEED;
        }
        if (reverseHeld) {
            return State.REVERSING;
        }
        if (intakeHeld) {
            return State.INTAKING;
        }
        return State.IDLE;
    }

    /** Power for the intake motor and the two intake servos. */
    public static double intakePower(State state) {
        switch (state) {
            case INTAKING:
            case FEEDING:
                return ShooterConfig.INTAKE_POWER;
            case REVERSING:
                return -ShooterConfig.INTAKE_POWER;
            default:
                return 0;
        }
    }

    /** Power for the transfer motor that pushes balls up into the flywheel. */
    public static double transferPower(State state) {
        switch (state) {
            case FEEDING:
                return ShooterConfig.TRANSFER_POWER;
            case INTAKING:
                return ShooterConfig.TRANSFER_RUNS_WHILE_INTAKING
                        ? ShooterConfig.TRANSFER_POWER
                        : 0;
            case REVERSING:
                return -ShooterConfig.TRANSFER_POWER;
            default:
                return 0;
        }
    }
}
