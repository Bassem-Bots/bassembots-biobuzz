package org.firstinspires.ftc.teamcode.auto.autold;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** Red path with the turret tracking the red goal. Does not shoot. */
@Disabled
@Autonomous(name = "Tracking Auto Red", group = "Autonomous")
public class TrackingAutoRed extends TrackingAuto {
    public TrackingAutoRed() {
        super("RED", PoseFactory.degrees(), false);
    }
}
