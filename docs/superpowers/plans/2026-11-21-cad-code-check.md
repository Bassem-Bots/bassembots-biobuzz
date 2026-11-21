# CAD-to-Code Check Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the code's robot constants match the robot in `Gobilda.step`, and record which constants the CAD could not confirm.

**Architecture:** The CAD check found exactly one code value that disagrees with the robot: the turret gear ratio. The fix replaces the hard-coded ratio with tooth counts and derives ticks per degree from them. Everything else is either consistent or cannot be read from this CAD and is listed for checking on the real robot.

**Tech Stack:** FTC SDK 12.0.0, Java 8 source level, JUnit 4.

**Spec:** None. The CAD Findings section below is the spec. Source file: `/Users/aj/Desktop/robotics/Gobilda.step` (Onshape export, 594 MB, 1,608 part instances, units in metres).

Work on the existing branch `turret-tracking-while-moving`.

## CAD Findings

Measured by parsing the STEP assembly tree, part placements, vertex bounding boxes and cylinder axes. CAD axes: X is left/right, Y is up, Z is front/back with the intake at +Z.

### Disagrees with the code

| Item | Code | CAD | Decision |
|---|---|---|---|
| Turret ring gear teeth | 48 (`TurretConstants.EXTERNAL_GEAR_RATIO = 2.4`, comment says 48/20) | 50 teeth, 156 mm outside diameter, axis vertical at X 0.3, Z -94 | **50**, confirmed by the user on 2026-11-21. Ratio becomes 2.5. |

Effect of the wrong value: every turret angle the code reports is 4.2% too large. At a real 172.8 degrees the code thinks it is at the 180 degree soft limit.

### Agrees with the code

| Item | Code | CAD |
|---|---|---|
| Turret pinion | 20 teeth | Part named `Spur gear (20 teeth)`; 20 teeth counted from geometry |
| Turret motor | 435 RPM, 383.6 ticks/rev | Generic Yellow Jacket, RPM not marked. User confirmed 435 RPM. |
| Drive motors | 4 motors | 4 x 5203-2402-0019 (312 RPM), one per mecanum wheel |
| Intake | `intake_motor` plus `left_intake` / `right_intake` CR servos | 1 x 5203-2402-0051 (117 RPM) geared 100:20 to a 7-wheel roller, plus 2 x 2000-0025-0003 servos each on a 72 mm wheel |
| Shooter | `shooter_motor`, open loop | 1 Yellow Jacket on the turret, 60-tooth to 20-tooth belt to two 96 mm flywheel wheels |
| Transfer | `transfer_motor` | Not in the CAD. User confirmed the motor exists on the robot. |

### The CAD cannot confirm these

| Item | Code value | Why not |
|---|---|---|
| Camera aim (which way the lens faces, tilt) | `CameraConfig.CAMERA_PITCH_DEG = 45` | No camera body in the CAD, only its mounting pad. Direction and tilt confirmed by the team (see Camera mount below) |
| Pinpoint pod offsets | X -2.2609 in, Y -1.6412 in (`utils/pedro/Constants.java:34-35`) | No Pinpoint or odometry pods in the CAD |
| Turret soft limits | -135 to 180 degrees | No hard stops or wiring in the CAD |
| Motor directions, ports, encoder polarity | `RobotHardware.java`, `POWER_SIGN` | Not CAD information |

### Camera mount (checked 2026-11-21, after the gearing task)

The mount is a raised pad on top of the turret part named `Part 3`, above the flywheel.

| Measurement | Value |
|---|---|
| Pad | 50 mm x 50 mm, 15 mm tall, top face flat and horizontal |
| Holes | four M4 holes on a 32 mm square, drilled vertically, with nut slots underneath |
| Left/right position | centred on the turret rotation axis (both at X 0.3 mm) |
| Front/back position | pad centre is 82 mm from the turret rotation axis, on the intake side with the turret as drawn |
| Height | top face is 358 mm (14.1 in) above the floor |

What this means for the code:

- No sideways offset, so `BEARING_OFFSET_DEG = 0` is right as far as the mount goes.
- Confirmed by the team on 2026-11-21: the lens faces the shooter motor side of the turret (the way the balls leave), tilted 45 degrees up, upright.
- The camera therefore sits 82 mm behind the turret axis along its own view and reads bearings slightly small (about 8% at 1 m, 4% at 2 m). The error is zero when the tag is centred, so the turret still settles on the tag. No code change made for this.
- The 45 degree tilt is corrected in code: `CameraConfig.CAMERA_PITCH_DEG` and `TurretMath.levelBearingDeg`.
- The camera runs at 1280 x 800 (about 70 degrees wide, 47 degrees tall). With the 45 degree tilt it only sees from about 20 to 68 degrees above level. A tag lower than 20 degrees above the camera is out of the picture.

### Other things noticed in the CAD

- **Turret gears do not mesh as drawn.** The ring gear is module 3.0 and the pinion is module 2.6, and the pinion sits 6.5 mm off the motor shaft axis. One of the two gear models is a stand-in. The tooth count used here (50) comes from the user's confirmation, not from the mesh.
- **Footprint is 18.25 in wide by 18.57 in long**, 14.33 in tall, measured from part vertices with the turret as drawn. Check this against the size limit in the game manual.
- **Turret axis is 106 mm behind the centre of the wheelbase.** Wheel hubs are at X +/-207 mm, Z +144 and -120 mm (track 414 mm, wheelbase 264 mm, 104 mm wheels). No code uses these today.
- **Motor count:** the code needs 8 DC motor ports, so a Control Hub plus an Expansion Hub. Neither hub is in the CAD.
- One 264 mm standoff in the CAD has a 5 m long face. It is a modelling glitch and was ignored.

## Global Constraints

- Turret gear teeth: ring 50, pinion 20. Turret motor: 383.6 ticks per output revolution.
- Do not change the soft limits, the sign constants, or any hardware map name.
- `TurretConstants` must stay free of `android.*` and `com.qualcomm.*` imports so it loads in JVM unit tests.
- Build and test check: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug` ends with `BUILD SUCCESSFUL`.

## Review Focus

1. The real ring gear is not 50 teeth after all: the Turret Tuner check in Task 1 Step 6 catches it (commanded 45 degrees does not match a measured 45 degrees).
2. The `kV` starting value is stale after the ratio change: Task 1 Step 3 updates it with the new free speed.
3. A leftover use of the old ratio name anywhere in the code: Task 1 Step 3 greps for it.

No other failure modes apply; this change is one derived constant.

---

### Task 1: Turret gearing from tooth counts

**Files:**
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretConstants.java` (the MECHANICAL block and the `kV` comment and value)
- Modify: `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/TeleMain.java` (one telemetry line)
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/TurretConstantsTest.java` (create)

**Interfaces:**
- Produces, all `public static final` in `TurretConstants`:
  - `int TURRET_GEAR_TEETH = 50`
  - `int PINION_TEETH = 20`
  - `double TICKS_PER_TURRET_REV` = `GOBILDA_MOTOR_TICKS * TURRET_GEAR_TEETH / PINION_TEETH`
  - `double TICKS_PER_DEGREE` = `TICKS_PER_TURRET_REV / 360.0` (name unchanged, existing callers keep working)
- Removes: `EXTERNAL_GEAR_RATIO`

- [ ] **Step 1: Write the failing test**

```java
package org.firstinspires.ftc.teamcode.helpers;

import static org.junit.Assert.assertEquals;

import org.junit.Test;

public class TurretConstantsTest {

    // 435 RPM Yellow Jacket (383.6 ticks/rev) through a 20-tooth pinion on a 50-tooth ring
    @Test
    public void ticksPerTurretRevMatchesFiftyToTwentyGearing() {
        assertEquals(959.0, TurretConstants.TICKS_PER_TURRET_REV, 1e-9);
    }

    @Test
    public void ticksPerDegreeIsDerivedFromTheGearing() {
        assertEquals(959.0 / 360.0, TurretConstants.TICKS_PER_DEGREE, 1e-9);
    }
}
```

- [ ] **Step 2: Run it to verify it fails**

Run: `./gradlew :TeamCode:testDebugUnitTest --tests '*TurretConstantsTest'`
Expected: compilation failure, `TICKS_PER_TURRET_REV` not found.

- [ ] **Step 3: Change the constants**

  In `TurretConstants`, replace `EXTERNAL_GEAR_RATIO` with the four constants in the Interfaces block. Comment the tooth counts as "confirmed against CAD and by the team, 2026-11-21". Set `kV = 0.00096` and change its comment to the new free speed: 435 RPM / 2.5 = 174 RPM = 1044 deg/s.

  Then run `grep -rn "EXTERNAL_GEAR_RATIO\|48/20\|2\.4" TeamCode/src` and fix every hit that refers to the turret ratio. Expected after fixing: no hits.

- [ ] **Step 4: Show raw encoder ticks in the Turret Tuner**

  In `TeleMain`, add one telemetry line after `Turret Angle`: `Encoder ticks` showing `turret.getTicks()` and, in the same line, the expected ticks for the current target (`targetDeg * TurretConstants.TICKS_PER_DEGREE`, rounded). Format: `"%d (target %.0f)"`.

- [ ] **Step 5: Run tests and build**

Run: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
Expected: `BUILD SUCCESSFUL`, 13 tests passed (11 existing plus 2 new).

- [ ] **Step 6: Robot check (deferred until the robot is built)**

  Put a mark on the turret and one on the frame at the zero position. In Turret Tuner, press dpad right (+45 degrees) and measure the real angle. Pass: within 2 degrees of 45. If it reads about 46.9 degrees, the real ring gear is 48 teeth: set `TURRET_GEAR_TEETH = 48`. If it is off by more than that, the motor is not 435 RPM: check its label and set `GOBILDA_MOTOR_TICKS`.

- [ ] **Step 7: Commit**

```bash
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretConstants.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/TeleMain.java TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/TurretConstantsTest.java docs/superpowers/plans/2026-11-21-cad-code-check.md
git commit -m "turret: 50:20 gearing from CAD, derive ticks per degree from tooth counts"
```
