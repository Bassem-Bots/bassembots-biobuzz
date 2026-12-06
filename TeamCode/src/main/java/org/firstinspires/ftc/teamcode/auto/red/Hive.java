package org.firstinspires.ftc.teamcode.auto.red;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;
import static com.pedropathing.ivy.groups.Groups.parallel;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.helpers.AutoActions;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.utils.pedro.Constants;

@Autonomous(name = "Hive Side", group = "Autonomous")
public class Hive extends LinearOpMode {

    private Follower follower;
    private RobotHardware robot;
    private Flywheel flywheel;
    private AutoActions actions;
    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(8, 8, 270);
    private final Pose path1Control1 = poseFactory.of(19.6226, 19.3081, 0);
    private final Pose point2Start = poseFactory.of(8, 8, 270);
    private final Pose point2 = poseFactory.of(56, 8, 270);
    private final Pose point3 = poseFactory.of(10.0478, 94.9977, 270);
    private final Pose point3Control1 = poseFactory.of(18.4017, 56.9963, 0);

    // The intake path (path1) ends in the corner. If the robot cannot quite reach
    // the end (a ball jammed against the wall, wheels slipping), it gives up after
    // this long (ms) and drives back anyway. Too short cuts the intake run short.
    private static final double INTAKE_PATH_LIMIT_MS = 3000;

    // How long (ms) the robot stays at the end of the intake path, intake still
    // running, before it drives back. This is the extra time to pick up balls.
    private static final double INTAKE_DWELL_MS = 2000;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                actions.shoot(true),
                // Whichever comes first: the end of the intake path or the time limit
                follow(follower, path1()).raceWith(waitMs(INTAKE_PATH_LIMIT_MS)),
                waitMs(INTAKE_DWELL_MS),
                parallel(follow(follower, path2()), actions.shooterOn()),
                waitMs(1000),
                actions.shoot(false),
                follow(follower, path3())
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

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).constant(point3);
    }
}
