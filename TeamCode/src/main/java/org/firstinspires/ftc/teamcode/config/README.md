# Robot settings

Every number you might want to change lives in this folder. Each value has a comment
above it saying what it does and when to change it.

| File | What is in it |
|---|---|
| `HardwareConfig.java` | Device names (must match the Driver Station configuration) and motor directions |
| `DriverConfig.java` | Gamepad behaviour: whether the turret starts in tracking, trigger threshold |
| `ShooterConfig.java` | Flywheel, intake and transfer powers, spin-up time |
| `TurretConfig.java` | Turret on/off switch (`ENABLED`, currently off), gearing, soft limits, tracking gains and direction signs |
| `CameraConfig.java` | Camera tilt, resolution, lens calibration, exposure, detection speed |
| `TipConfig.java` | Goal tip check in the "Hive Side" autonomous: on/off switch, how far the goal must turn or move to count as tipped, timing. Test it with the "Tip Check" opmode |

After changing a value, rebuild and install the app on the robot.

Not in this folder:

- Autonomous drive tuning and odometry pod offsets: `utils/pedro/Constants.java` (Pedro Pathing writes its tuning there).
- Autonomous paths: the pose values at the top of each file in `auto/red/`. The older tracking autos are in `auto/autold/`.
- Which button does what: `teleop/AllianceTeleOp.java`.
