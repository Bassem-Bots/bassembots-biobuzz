package org.firstinspires.ftc.teamcode.auto.autold;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.config.AutoConfig;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import org.firstinspires.ftc.teamcode.helpers.Flywheel;
import org.firstinspires.ftc.teamcode.helpers.RobotHardware;
import org.firstinspires.ftc.teamcode.helpers.ShooterMath;
import org.firstinspires.ftc.teamcode.helpers.Turret;
import org.firstinspires.ftc.teamcode.helpers.TurretTracker;
import org.firstinspires.ftc.teamcode.utils.pedro.Constants;

/**
 * Autonomous with the turret tracking the alliance's goal tags by camera the whole
 * time, the same way it does in Tele Red / Tele Blue.
 *
 * Drives the same path as the "Blue" / "AutoPath" autonomous opmodes, with the
 * intake running. Two versions per alliance:
 *   no shoot  the turret tracks, the flywheel stays off
 *   shoot     the flywheel spins up at the start; at the shooting spot the robot
 *             stops, waits for the camera to find the goal, and feeds balls
 *             without waiting for the flywheel (times in AutoConfig), then drives on
 */
public abstract class TrackingAuto extends LinearOpMode {

    private enum Phase { DRIVING, AIMING, SHOOTING }

    private final String alliance;
    private final boolean shoot;

    private final Pose start;
    private final Pose nudge;
    private final Pose shootSpot;
    private final Pose point3;
    private final Pose point4;

    private Follower follower;
    private RobotHardware robot;
    private Turret turret;
    private Flywheel flywheel;
    private TurretTracker tracker;

    private Phase phase = Phase.DRIVING;
    private long phaseStartNanos = 0;

    /**
     * @param alliance "RED" or "BLUE": whose goal tags the turret follows
     * @param poses    turns the red-side path points into this alliance's points
     * @param shoot    true = stop and shoot at the shooting spot
     */
    protected TrackingAuto(String alliance, PoseFactory poses, boolean shoot) {
        this.alliance = alliance;
        this.shoot = shoot;

        // Same points as Red2Tip / Blue2Tip
        start = poses.of(8, 11, 90 + 180);
        nudge = poses.of(7.9809, 8.0191, 90 + 180);
        shootSpot = poses.of(28.7902, 120.7993, 80);
        point3 = poses.of(12, 47, 0);
        point4 = poses.of(7.003, 119.6526, 94);
    }

    private Command routine() {
        Command toShootSpot = sequential(
                follow(follower, Paths.line(start, nudge).linear(start, nudge)),
                follow(follower, Paths.line(nudge, shootSpot).tangent()));
        Command afterShootSpot = sequential(
                follow(follower, Paths.line(shootSpot, point3).constant(point3)),
                follow(follower, Paths.line(point3, point4).tangent()));

        if (!shoot) {
            return sequential(toShootSpot, afterShootSpot);
        }
        return sequential(
                toShootSpot,
                hold(follower, shootSpot),
                instant(() -> enter(Phase.AIMING)),
                waitUntil(() -> tracker.hasAim() || secondsInPhase() >= AutoConfig.AIM_WAIT_SEC),
                instant(() -> enter(Phase.SHOOTING)),
                waitMs(AutoConfig.SHOOT_SEC * 1000),
                instant(() -> {
                    enter(Phase.DRIVING);
                    flywheel.setOn(false);
                }),
                afterShootSpot);
    }

    private void enter(Phase next) {
        phase = next;
        phaseStartNanos = System.nanoTime();
    }

    private double secondsInPhase() {
        return (System.nanoTime() - phaseStartNanos) / 1e9;
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        robot = new RobotHardware(hardwareMap);
        robot.init();
        robot.enableManualBulkCaching();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        turret = new Turret(robot.shooterTurnMotor);
        flywheel = new Flywheel(robot.shooterMotor, robot.shooterMotor2);
        tracker = new TurretTracker(hardwareMap, turret, alliance);

        telemetry.addLine("Tracking Auto " + alliance + (shoot ? ", SHOOT" : ", no shoot"));
        if (TurretConfig.ENABLED) {
            telemetry.addLine("Turret must be pointing straight ahead now");
        }
        telemetry.update();

        waitForStart();

        try {
            if (shoot) {
                // Spin up on the way so the wheel is ready on arrival
                flywheel.setOn(true);
            }
            schedule(routine());

            while (opModeIsActive()) {
                robot.clearBulkCache();

                follower.update();
                Scheduler.execute();

                tracker.update();

                flywheel.setTargetRpm(ShooterMath.targetRpm(
                        tracker.hasRange(), tracker.getRangeIn(), 0));
                flywheel.update();
                runIntakeAndFeeder();

                addTelemetry();
            }
        } finally {
            turret.stop();
            flywheel.stop();
            setIntake(0);
            robot.transferMotor.setPower(0);
            tracker.close();
        }
    }

    /**
     * Driving: intake on, transfer off, so balls are collected but not pushed into
     * the wheel. Shooting: intake and transfer run the whole time, without
     * waiting for the flywheel.
     */
    private void runIntakeAndFeeder() {
        if (phase == Phase.DRIVING) {
            setIntake(ShooterConfig.INTAKE_POWER);
            robot.transferMotor.setPower(0);
            return;
        }
        boolean feed = phase == Phase.SHOOTING;
        setIntake(feed ? ShooterConfig.INTAKE_POWER : 0);
        robot.transferMotor.setPower(feed ? ShooterConfig.TRANSFER_POWER : 0);
    }

    private void setIntake(double power) {
        robot.intakeMotor.setPower(power);
        robot.left_intake.setPower(power);
        robot.right_intake.setPower(power);
    }

    private void addTelemetry() {
        telemetry.addData("Auto", "%s %s, %s", alliance, shoot ? "shoot" : "no shoot", phase);
        if (shoot) {
            flywheel.addTelemetry(telemetry);
        }
        tracker.addTelemetry(telemetry);
        if (TurretConfig.ENABLED) {
            telemetry.addData("Turret Angle", "%.2f", turret.getDegrees());
        }
        telemetry.addData("x / y / heading", "%.1f / %.1f / %.1f",
                follower.pose().x(), follower.pose().y(), follower.pose().heading());
        telemetry.update();
    }
}
