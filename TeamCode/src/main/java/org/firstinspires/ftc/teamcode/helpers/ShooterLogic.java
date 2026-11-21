package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Decides what the intake and the transfer (ball feeder) do. No hardware classes in
 * here so it can be unit tested on a laptop (see ShooterLogicTest).
 *
 * Nothing in here waits for the flywheel: while the shoot trigger is held the intake
 * and transfer run, whatever speed the wheel is at. (The wait-for-speed rule was
 * removed on 2026-11-21 at the tournament because it was holding the transfer back.)
 */
public final class ShooterLogic {

    public enum State { IDLE, INTAKING, FEEDING, REVERSING }

    private ShooterLogic() {
    }

    /** Feeding wins over reversing, which wins over intaking. */
    public static State decide(
            boolean feedHeld, boolean reverseHeld, boolean intakeHeld) {
        if (feedHeld) {
            return State.FEEDING;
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
