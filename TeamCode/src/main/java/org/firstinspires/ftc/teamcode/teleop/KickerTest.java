package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoController;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.config.HardwareConfig;

import java.util.List;

/**
 * Kicker test. Steps the kicker servo through a list of positions so you can see
 * which ones work. The drive, turret, flywheel and intake motors do not move.
 *
 * Gamepad 1:
 *   A                    next position in the list (after the last it goes back to the first)
 *   B                    previous position
 *   Dpad up / down       fine adjust +/- 0.01
 *   Dpad right / left    choose WHICH servo output is driven (see below)
 *
 * Nothing is moved until the first press of A or B. Write down the position where
 * the kicker is off and the one where it is engaged, then put them in ShooterConfig
 * as KICKER_OFF_POS and KICKER_ENGAGED_POS.
 *
 * If the kicker does not move at all: it may be plugged into a different port from
 * the one in the robot configuration. Press dpad right to leave "kicker (by name)"
 * and drive each servo port of each hub directly, port 0 to 5, pressing A a few
 * times on each. If the kicker moves on one of them, that is the port it is really
 * plugged into. (The intake servos will spin when you reach their ports. That is
 * expected.) If it moves on none, the fault is the servo, its cable or its plug.
 *
 * If the kicker spins without stopping at most positions and only stops near 0.50,
 * it is a continuous-rotation servo, not a position servo.
 */
@Disabled
@TeleOp(name = "Kicker Test", group = "Linear Opmode")
public class KickerTest extends LinearOpMode {

    private static final double[] POSITIONS =
            {0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0};
    private static final int PORTS_PER_HUB = 6;

    @Override
    public void runOpMode() {
        Servo kicker;
        try {
            kicker = hardwareMap.get(Servo.class, HardwareConfig.KICKER_SERVO);
        } catch (RuntimeException e) {
            kicker = null;
        }
        List<ServoController> hubs = hardwareMap.getAll(ServoController.class);

        telemetry.addLine(kicker == null
                ? "KICKER NOT FOUND: no servo named \"" + HardwareConfig.KICKER_SERVO
                        + "\" in the active robot configuration"
                : "Kicker found on port " + kicker.getPortNumber()
                        + ". Press start, then A to step through the positions.");
        telemetry.update();

        waitForStart();

        // 0 = the kicker by its configured name; 1.. = hub servo ports driven directly
        int target = 0;
        int targetCount = 1 + hubs.size() * PORTS_PER_HUB;
        int index = -1;
        double position = -1;
        boolean lastA = false, lastB = false, lastUp = false, lastDown = false;
        boolean lastLeft = false, lastRight = false;

        while (opModeIsActive()) {
            boolean moved = false;
            if (gamepad1.dpad_right && !lastRight) {
                target = (target + 1) % targetCount;
            }
            if (gamepad1.dpad_left && !lastLeft) {
                target = (target + targetCount - 1) % targetCount;
            }
            if (gamepad1.a && !lastA) {
                index = (index + 1) % POSITIONS.length;
                position = POSITIONS[index];
                moved = true;
            }
            if (gamepad1.b && !lastB) {
                index = index <= 0 ? POSITIONS.length - 1 : index - 1;
                position = POSITIONS[index];
                moved = true;
            }
            if (gamepad1.dpad_up && !lastUp) {
                position = Range.clip((position < 0 ? 0 : position) + 0.01, 0, 1);
                moved = true;
            }
            if (gamepad1.dpad_down && !lastDown) {
                position = Range.clip((position < 0 ? 0 : position) - 0.01, 0, 1);
                moved = true;
            }
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;

            String driving;
            if (target == 0) {
                driving = kicker == null
                        ? "kicker (by name): NOT FOUND in the active configuration"
                        : "kicker (by name), configured on port " + kicker.getPortNumber();
                if (moved && kicker != null) {
                    kicker.setPosition(position);
                }
            } else {
                int hubIndex = (target - 1) / PORTS_PER_HUB;
                int port = (target - 1) % PORTS_PER_HUB;
                ServoController hub = hubs.get(hubIndex);
                driving = String.format("hub %d of %d (%s), servo port %d, driven directly",
                        hubIndex + 1, hubs.size(), hub.getConnectionInfo(), port);
                if (moved) {
                    hub.pwmEnable();
                    hub.setServoPosition(port, position);
                }
            }

            telemetry.addData("Driving", driving);
            telemetry.addData("Position sent", position < 0
                    ? "nothing yet, press A" : String.format("%.2f", position));
            telemetry.addLine("A = next   B = previous   Dpad up / down = fine +/- 0.01");
            telemetry.addLine("Dpad right / left = try another servo port");
            telemetry.update();
        }
    }
}
