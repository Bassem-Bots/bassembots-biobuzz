package org.firstinspires.ftc.teamcode.helpers;

import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.helpers.ShooterLogic.State;

/**
 * Runs the intake, the transfer (ball feeder) and the flywheel together.
 * The rules are in ShooterLogic; the flywheel speed control is in Flywheel.
 */
public class IntakeShooter {

    private final Flywheel flywheel;
    private final DcMotor intake;
    private final DcMotor transfer;

    private State state = State.IDLE;

    public IntakeShooter(Flywheel flywheel, DcMotor intake, DcMotor transfer) {
        this.flywheel = flywheel;
        this.intake = intake;
        this.transfer = transfer;
    }

    /**
     * Call every loop.
     *
     * @param intakeHeld  run the intake inward
     * @param feedHeld    shoot: spins the flywheel up if it is off, and runs the
     *                    intake and transfer straight away (no waiting for speed)
     * @param reverseHeld run the intake and transfer backwards to clear a jam
     */
    public void update(boolean intakeHeld, boolean feedHeld, boolean reverseHeld) {
        update(intakeHeld, feedHeld, true, reverseHeld);
    }

    /**
     * Same, but the transfer can be held back while the robot is still lining up.
     *
     * @param shootHeld the shoot trigger is held: spins the flywheel up if it is off
     * @param feedReady the robot is locked on, so the intake and transfer may run.
     *                  While false the flywheel still spins up but nothing feeds.
     */
    public void update(boolean intakeHeld, boolean shootHeld, boolean feedReady,
                       boolean reverseHeld) {
        // Asking to shoot switches the flywheel on. It is never switched off here:
        // it stays spinning for the next shot until the driver turns it off.
        if (shootHeld) {
            flywheel.setOn(true);
        }
        flywheel.update();

        state = ShooterLogic.decide(shootHeld && feedReady, reverseHeld, intakeHeld);

        intake.setPower(ShooterLogic.intakePower(state));
        transfer.setPower(ShooterLogic.transferPower(state));
    }

    public State getState() {
        return state;
    }

    public void stop() {
        state = State.IDLE;
        flywheel.stop();
        intake.setPower(0);
        transfer.setPower(0);
    }
}
