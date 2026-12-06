package org.firstinspires.ftc.teamcode.auto.autold;

import com.pedropathing.api.PoseFactory;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

/** Blue path (same mirroring as Blue2Tip) with the turret tracking the blue goal. Does not shoot. */
@Disabled
@Autonomous(name = "Tracking Auto Blue", group = "Autonomous")
public class TrackingAutoBlue extends TrackingAuto {
    public TrackingAutoBlue() {
        super("BLUE", PoseFactory.degrees().mirrorY(70.25).mirrorY(70), false);
    }
}
