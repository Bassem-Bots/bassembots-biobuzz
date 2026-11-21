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
        // Asking to shoot switches the flywheel on. It is never switched off here:
        // it stays spinning for the next shot until the driver turns it off.
        // (It will not restart a flywheel that was stopped to protect the motor;
        // that needs the driver's B button.)
        if (feedHeld) {
            flywheel.requestOn();
        }
        flywheel.update();

        state = ShooterLogic.decide(feedHeld, reverseHeld, intakeHeld);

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
