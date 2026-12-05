package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.config.DriverConfig;

@TeleOp(name = "Tele Main", group = "Linear Opmode")
public class TeleMain extends AllianceTeleOp {
    public TeleMain() {
        super(DriverConfig.MAIN_ALLIANCE);
    }
}
