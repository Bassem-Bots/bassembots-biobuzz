package org.firstinspires.ftc.teamcode.helpers;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.repeat;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;

import org.firstinspires.ftc.teamcode.config.ShooterConfig;

/**
 * Shooting and intaking steps for the autonomous opmodes (auto/red), copied from
 * biobuzz-2027. The opmode must call flywheel.update() every loop, otherwise the
 * flywheel never changes speed.
 */
@Config
public class AutoActions {
    // Tune these on the field
    public static double SPIN_UP_MS = 2500;
    public static double FEED_MS = 5000;
    public static double TRANSFER_POWER = 0.6;

    private final RobotHardware robot;
    private final Flywheel flywheel;

    public AutoActions(RobotHardware robot, Flywheel flywheel) {
        this.robot = robot;
        this.flywheel = flywheel;
    }

    public Command intakeOn() {
        return instant(() -> setIntake(ShooterConfig.INTAKE_POWER));
    }

    public Command intakeOff() {
        return instant(() -> setIntake(0));
    }

    /** Start the flywheel. Run it in parallel with driving so it is up to speed on arrival. */
    public Command shooterOn() {
        return instant(() -> {
            flywheel.setTargetRpm(ShooterConfig.DEFAULT_SHOOT_RPM);
            flywheel.setOn(true);
        });
    }

    public Command shooterOn(double rpm) {
        return instant(() -> {
            flywheel.setTargetRpm(rpm);
            flywheel.setOn(true);
        });
    }

    /** Wait for the flywheel to spin up, feed every ball, then shut the flywheel and transfer off. */
    public Command shoot(boolean spinUp) {
        return sequential(
                shooterOn(),
                intakeOn(),
                waitMs(spinUp ? SPIN_UP_MS : 0),
                repeat(sequential(
                        instant(() -> robot.transferMotor.setPower(TRANSFER_POWER)),
                        waitMs(980),
                        instant(() -> robot.transferMotor.setPower(0)),
                        waitMs(20)
                ), (int) (FEED_MS / 1000)),
                instant(() -> {
                    robot.transferMotor.setPower(0);
                    flywheel.setOn(false);
                })
        );
    }

    public void stopAll() {
        setIntake(0);
        robot.transferMotor.setPower(0);
        flywheel.stop();
    }

    private void setIntake(double power) {
        robot.intakeMotor.setPower(power);
        robot.left_intake.setPower(power);
        robot.right_intake.setPower(power);
    }
}
