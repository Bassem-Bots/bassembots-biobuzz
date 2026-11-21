package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.helpers.ShooterLogic.State;
import org.junit.Before;
import org.junit.Test;

public class ShooterLogicTest {

    @Before
    public void settings() {
        ShooterConfig.INTAKE_POWER = 1.0;
        ShooterConfig.TRANSFER_POWER = 1.0;
        ShooterConfig.TRANSFER_RUNS_WHILE_INTAKING = false;
    }

    @Test
    public void feedWaitsUntilFlywheelIsReady() {
        assertEquals(State.WAITING_FOR_SPEED, ShooterLogic.decide(true, false, false, false));
        assertEquals(State.FEEDING, ShooterLogic.decide(true, false, false, true));
    }

    @Test
    public void feedBeatsReverseBeatsIntake() {
        assertEquals(State.FEEDING, ShooterLogic.decide(true, true, true, true));
        assertEquals(State.REVERSING, ShooterLogic.decide(false, true, true, true));
        assertEquals(State.INTAKING, ShooterLogic.decide(false, false, true, true));
        assertEquals(State.IDLE, ShooterLogic.decide(false, false, false, true));
    }

    @Test
    public void transferOnlyRunsForwardWhenFeeding() {
        assertEquals(1.0, ShooterLogic.transferPower(State.FEEDING), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.WAITING_FOR_SPEED), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.INTAKING), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.IDLE), 1e-9);
        assertEquals(-1.0, ShooterLogic.transferPower(State.REVERSING), 1e-9);
    }

    @Test
    public void transferCanBeAllowedWhileIntaking() {
        ShooterConfig.TRANSFER_RUNS_WHILE_INTAKING = true;
        assertEquals(1.0, ShooterLogic.transferPower(State.INTAKING), 1e-9);
    }

    @Test
    public void intakeRunsWhenIntakingOrFeeding() {
        assertEquals(1.0, ShooterLogic.intakePower(State.INTAKING), 1e-9);
        assertEquals(1.0, ShooterLogic.intakePower(State.FEEDING), 1e-9);
        assertEquals(0.0, ShooterLogic.intakePower(State.WAITING_FOR_SPEED), 1e-9);
        assertEquals(-1.0, ShooterLogic.intakePower(State.REVERSING), 1e-9);
    }
}
