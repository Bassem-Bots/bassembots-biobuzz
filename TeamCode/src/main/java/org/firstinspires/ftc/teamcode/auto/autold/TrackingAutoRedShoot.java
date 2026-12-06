package org.firstinspires.ftc.teamcode.auto.autold;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** Red path with the turret tracking the red goal. Stops and shoots at the shooting spot. */
@Disabled
@Autonomous(name = "Tracking Auto Red Shoot", group = "Autonomous")
public class TrackingAutoRedShoot extends TrackingAuto {
    public TrackingAutoRedShoot() {
        super("RED", PoseFactory.degrees(), true);
    }
}
