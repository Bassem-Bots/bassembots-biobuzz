package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.TipConfig;
import org.firstinspires.ftc.teamcode.helpers.GoalTipWatch;

/**
 * Tip check test. Moves NOTHING: it shows what the "Hive Side" autonomous would
 * decide about the goal, so the numbers in config/TipConfig.java can be set.
 *
 *   1. Put the robot where it starts the autonomous, facing the goal, with the
 *      goal standing normally. Wait for "READY".
 *   2. Press A. The robot remembers the goal as it is now.
 *   3. Tip the goal by hand (do not move the robot) and read "Result". It keeps
 *      updating, so you can also stand the goal back up and watch it change.
 *   4. Press X to start over.
 *
 * "turned" and "moved" are what TIP_ANGLE_DEG and TIP_SHIFT_IN are compared with.
 * Pick values well above what an untouched goal reads and well below a tipped one.
 */
@TeleOp(name = "Tip Check", group = "Linear Opmode")
public class TipCheck extends LinearOpMode {

    @Override
    public void runOpMode() {
        GoalTipWatch watch = new GoalTipWatch(hardwareMap);
        boolean comparing = false;
        String result = "looking...";
        boolean lastA = false;
        boolean lastX = false;

        telemetry.addLine("Tip Check: nothing on the robot will move");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                watch.update();

                if (gamepad1.a && !lastA && !comparing) {
                    watch.lockBefore();
                    watch.startCheck();
                    comparing = true;
                    result = "looking...";
                }
                if (gamepad1.x && !lastX) {
                    watch.reset();
                    comparing = false;
                }
                lastA = gamepad1.a;
                lastX = gamepad1.x;

                // Keep checking over and over so the result follows the goal live
                if (comparing && watch.isDecided()) {
                    result = watch.result();
                    watch.startCheck();
                }

                if (comparing) {
                    telemetry.addData("Result", result);
                    telemetry.addData("Counts as tipped at", "%.0f deg or %.1f in",
                            TipConfig.TIP_ANGLE_DEG, TipConfig.TIP_SHIFT_IN);
                    telemetry.addLine("X = start over");
                } else {
                    watch.addTelemetry(telemetry);
                    telemetry.addLine("A = remember the goal as it is now");
                }
                watch.addCameraTelemetry(telemetry);
                telemetry.update();

                // Nothing here needs to run fast. Leave the processor to the camera.
                sleep(20);
            }
        } finally {
            watch.close();
        }
    }
}
