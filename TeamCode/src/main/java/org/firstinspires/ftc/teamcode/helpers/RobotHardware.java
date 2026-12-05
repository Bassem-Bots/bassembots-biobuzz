package org.firstinspires.ftc.teamcode.helpers;

import org.firstinspires.ftc.teamcode.config.HardwareConfig;
import org.firstinspires.ftc.teamcode.config.TurretConfig;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

public class RobotHardware {
    private final HardwareMap hwMap;
    private List<LynxModule> hubs;
    public DcMotor leftFrontDrive;
    public DcMotor rightFrontDrive;
    public DcMotor leftBackDrive;
    public DcMotor rightBackDrive;

    public DcMotorEx shooterMotor;
    public DcMotorEx shooterMotor2;
    // null while TurretConfig.ENABLED is false
    public DcMotorEx shooterTurnMotor;
    public DcMotor transferMotor;
    public DcMotor intakeMotor;

    public CRServo left_intake;
    public CRServo right_intake;
    // null if the kicker is not in the robot configuration
    public Servo kicker;

    public RobotHardware(HardwareMap hardwareMap) {
        hwMap = hardwareMap;
    }
    public void init() {
        leftFrontDrive = hwMap.get(DcMotor.class, HardwareConfig.LEFT_FRONT);
        rightFrontDrive = hwMap.get(DcMotor.class, HardwareConfig.RIGHT_FRONT);
        leftBackDrive = hwMap.get(DcMotor.class, HardwareConfig.LEFT_BACK);
        rightBackDrive = hwMap.get(DcMotor.class, HardwareConfig.RIGHT_BACK);

        shooterMotor = hwMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_MOTOR);
        shooterMotor2 = hwMap.get(DcMotorEx.class, HardwareConfig.SHOOTER_MOTOR_2);
        shooterTurnMotor = TurretConfig.ENABLED
                ? hwMap.get(DcMotorEx.class, HardwareConfig.TURRET_MOTOR)
                : null;
        intakeMotor = hwMap.get(DcMotor.class, HardwareConfig.INTAKE_MOTOR);
        transferMotor = hwMap.get(DcMotor.class, HardwareConfig.TRANSFER_MOTOR);

        left_intake = hwMap.get(CRServo.class, HardwareConfig.LEFT_INTAKE_SERVO);
        right_intake = hwMap.get(CRServo.class, HardwareConfig.RIGHT_INTAKE_SERVO);
        try {
            kicker = hwMap.get(Servo.class, HardwareConfig.KICKER_SERVO);
        } catch (RuntimeException e) {
            // Missing or configured as a different kind of device: run without it
            kicker = null;
        }

        leftFrontDrive.setDirection(HardwareConfig.LEFT_FRONT_DIRECTION);
        leftBackDrive.setDirection(HardwareConfig.LEFT_BACK_DIRECTION);
        rightFrontDrive.setDirection(HardwareConfig.RIGHT_FRONT_DIRECTION);
        rightBackDrive.setDirection(HardwareConfig.RIGHT_BACK_DIRECTION);
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        if (shooterTurnMotor != null) {
            shooterTurnMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            shooterTurnMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            shooterTurnMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        shooterMotor.setDirection(HardwareConfig.SHOOTER_DIRECTION);
        shooterMotor2.setDirection(HardwareConfig.SHOOTER_2_DIRECTION);
    }

    /**
     * Reads every encoder on a hub in one transaction per loop instead of one per
     * call, which makes the control loop much faster. After calling this you MUST
     * call clearBulkCache() once at the top of every loop or encoder values freeze.
     * Not enabled in init() because the autonomous opmodes never clear the cache.
     */
    public void enableManualBulkCaching() {
        hubs = hwMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    public void clearBulkCache() {
        if (hubs == null) {
            return;
        }
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
    }
}
