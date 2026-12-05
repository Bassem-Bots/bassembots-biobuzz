package org.firstinspires.ftc.teamcode.auto.red;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.commands.Commands.*;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.helpers.AutoActions;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.utils.pedro.Constants;

@Autonomous(name = "Red Parkside", group = "Autonomous")
public class Parking extends LinearOpMode {

    private Follower follower;
    private RobotHardware robot;
    private Flywheel flywheel;
    private AutoActions actions;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60.2023, 132.328, 90);
    private final Pose shoot = poseFactory.of(60.1381, 118, 90);
    private final Pose parkStart = poseFactory.of(60.1381, 118, 90);
    private final Pose park = poseFactory.of(12, 100, 90);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
//                parallel(follow(follower, shoot()), actions.shooterOn()),
//                waitMs(10000),
                actions.shoot(true),
                follow(follower, parkStart()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new RobotHardware(hardwareMap);
        robot.init();
        flywheel = new Flywheel(robot.shooterMotor, robot.shooterMotor2);
        actions = new AutoActions(robot, flywheel);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            flywheel.update();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        actions.stopAll();
    }

    public Path shoot() {
        return Paths.line(start, shoot).linear(start, shoot);
    }

    public Path parkStart() {
        return Paths.line(start, park).linear(start, park);
    }
    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
