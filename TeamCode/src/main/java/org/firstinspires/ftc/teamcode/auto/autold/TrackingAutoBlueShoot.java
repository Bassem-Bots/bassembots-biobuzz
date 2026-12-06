package org.firstinspires.ftc.teamcode.auto.autold;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** Blue path (same mirroring as Blue2Tip) with the turret tracking the blue goal. Stops and shoots at the shooting spot. */
@Disabled
@Autonomous(name = "Tracking Auto Blue Shoot", group = "Autonomous")
public class TrackingAutoBlueShoot extends TrackingAuto {
    public TrackingAutoBlueShoot() {
        super("BLUE", PoseFactory.degrees().mirrorY(70.25).mirrorY(70), true);
    }
}
