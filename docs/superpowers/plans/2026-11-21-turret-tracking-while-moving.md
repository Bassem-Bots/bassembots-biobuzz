# Turret Tracking While Moving Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make the turret keep its AprilTag cluster centered while the robot drives and spins, instead of only when the robot is still.

**Architecture:** Today the camera bearing is fed straight into a P loop on motor power. Replace that with three layers: (1) a fast encoder position loop on the turret motor, (2) a field-direction aim that is counter-rotated every loop using the Pinpoint heading and heading velocity, (3) vision that only *corrects* the field aim when a new frame arrives, using the turret/heading values from the moment that frame was captured. The camera settings are also fixed so the tag stays detectable during motion.

**Tech Stack:** FTC SDK 12.0.0 (VisionPortal, AprilTagProcessor, `AprilTagClusterDetection`), goBILDA Pinpoint (`GoBildaPinpointDriver`, device name `pinpoint`), JUnit 4 for the pure-math classes.

**Spec:** None exists. The Diagnosis section below is the spec; every task argues from it.

All paths below are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with `TeamCode/` or `docs/`.

## Diagnosis (what is wrong today)

Found by reading the code. Nothing here has been measured on the robot; Task 1 adds the telemetry that confirms or refutes items 1, 2 and 4.

| # | Issue | Where | Why it breaks tracking while moving |
|---|---|---|---|
| 1 | Camera exposure is left on auto | `teleop/TurretTracking.java:59-68`, `teleop/AllianceTeleOp.java:95-101` | Global shutter removes skew, not motion blur. At 640 px across about 61 degrees, a 200 deg/s spin moves the image about 2100 px/s. A 15 ms auto exposure smears the tag across about 30 px, so detection drops out exactly when the robot moves. |
| 2 | The loop is closed through the camera, latency included | `helpers/Turret.java:39-67` | The only feedback is the bearing, which is one camera frame plus MJPEG decode plus detection old. A delayed loop goes unstable once gain times delay gets near 1.5. So the gain that is stable is too low to keep up, and the gain that keeps up oscillates. This is why tuning never converges. |
| 3 | No feedforward for robot rotation | `helpers/Turret.java:60-61` | Power comes only from error. To counter a robot spin the turret needs real power, and with `kP = 0.02` that takes a large standing error. Half the camera view is about 30 degrees, so the tag leaves the frame before the turret has enough power. The Pinpoint already knows the heading rate and is not used in TeleOp. |
| 4 | Stale frames are treated as new | `TurretTracking.java:84-85`, `AllianceTeleOp.java:121` | `getDetections()` returns the same list until the next frame. The loop runs several times per frame and keeps pushing on a bearing the turret has already moved away from, which causes overshoot. |
| 5 | Target lost means stop and forget | `TurretTracking.java:92-96`, `AllianceTeleOp.java:130-134`, `Turret.java:70-73` | One dropped frame brakes the turret and clears state. With issue 1 causing dropouts during motion, the turret stops exactly when it should keep going. |
| 6 | Hard deadband plus `kS` jump | `Turret.java:55-61` | Inside 1.5 degrees power is 0, just outside it jumps to at least `kS` (0.07). That produces chatter at the edge and a standing 1.5 degree error. |
| 7 | Derivative is computed from camera bearing | `Turret.java:45-53` | Noisy and delayed, so `kD` is unusable (it is 0 today). The motor encoder gives a clean velocity for free. |
| 8 | No bulk caching, live view on | `helpers/RobotHardware.java`, both opmodes | Every encoder read is its own hub transaction and the live preview costs CPU. Both slow the control loop and the detector. |
| 9 | Target-finding code is duplicated | `TurretTracking.java:218-262`, `AllianceTeleOp.java:252-290` | Any fix has to be made twice. |

Not fixed by this plan, noted for later: `RobotHardware.init()` resets the turret encoder on every opmode init (`RobotHardware.java:51`), so the soft limits are only right if the turret is physically centered at each init. Translation (strafing past the tag) is corrected by vision only, not by odometry.

## Global Constraints

- Do not change the hardware map names: `shooter_turn_motor`, `pinpoint`, `Webcam 1`.
- Keep camera resolution 640x480 and the existing intrinsics in `TurretConstants`.
- Never call `resetPosAndIMU()` or `recalibrateIMU()` on the Pinpoint from TeleOp. Only heading differences are used, so no reset is needed.
- Soft limits stay `MIN_LIMIT_DEG = -135`, `MAX_LIMIT_DEG = 180` and must be enforced on every power write.
- Sign convention: turret degrees, robot heading and tag bearing are all positive counter-clockwise seen from above. This matches the committed `TRACK_SIGN`/`POWER_SIGN` values. Sign constants exist so a wrong assumption is a one-line flip.
- `TurretMath` and `AngleHistory` must not import any `android.*` or `com.qualcomm.*` class, so they run in plain JVM unit tests.
- Build check for every task: `./gradlew :TeamCode:assembleDebug` ends with `BUILD SUCCESSFUL`.

## Review Focus

1. Tag lost after it was acquired: turret keeps holding the last field direction and keeps counter-rotating with the robot. Pinned by the Task 4 robot check.
2. Aim direction outside the soft limits: turret goes to the equivalent angle 360 degrees away if one is inside the limits, otherwise to the nearer limit, and never pushes past it. Pinned by `wrapIntoLimits` tests in Task 2.
3. Frame timestamp unusable (in the future, or older than 0.5 s): fall back to a fixed latency, never index history with garbage. Pinned by `AngleHistory` clamp tests in Task 2 and the guard in Task 4.
4. Pinpoint missing or not responding: tracking still runs on vision alone with heading treated as 0, and telemetry says so. Pinned by the Task 4 robot check with the Pinpoint unplugged.
5. Switching MANUAL to TRACKING: the old aim is dropped, so the turret does not snap back to where it pointed before manual control. Pinned by the Task 5 robot check.

---

### Task 1: Vision pipeline that survives motion

**Files:**
- Create: `helpers/TurretVision.java`
- Modify: `helpers/TurretConstants.java` (add camera constants)
- Modify: `teleop/TurretTracking.java` (use `TurretVision`, delete `findRedTarget` and the portal setup)

**Interfaces:**
- Produces:
  - `TurretVision(HardwareMap hardwareMap, String alliancePrefix)` (prefix is `"RED"` or `"BLUE"`)
  - `boolean configureCameraIfReady()` returns true once manual exposure and gain have been applied
  - `AprilTagClusterDetection pollFresh()` returns the best matching cluster from a new frame, or null if there is no new frame or no match
  - `float getFps()`, `void close()`
  - Constants: `CAMERA_EXPOSURE_MS = 2`, `CAMERA_GAIN = 255`, `APRILTAG_DECIMATION = 3f`

- [ ] **Step 1: Add the three constants to `TurretConstants`** as `public static` (not final, so they can be tuned).

- [ ] **Step 2: Implement `TurretVision`**

  - Build the processor with the existing intrinsics, then `setDecimation(APRILTAG_DECIMATION)`.
  - Build the portal as today, plus `.enableLiveView(false)`.
  - `configureCameraIfReady()`: return false until `getCameraState() == VisionPortal.CameraState.STREAMING`. Then, once, set `ExposureControl` to `Mode.Manual` with `setExposure(CAMERA_EXPOSURE_MS, TimeUnit.MILLISECONDS)` and set `GainControl.setGain` to `CAMERA_GAIN` clipped to `getMinGain()..getMaxGain()`. Pattern to copy: `FtcRobotController/.../samples/ConceptAprilTagOptimizeExposure.java:196-206`.
  - `pollFresh()`: call `getFreshDetections()` (returns null when there is no new frame). Filter exactly as `findRedTarget` does today (cluster type, non-null metadata and `ftcPose`, name starts with the prefix, `abs(roll) < 90`, highest `percentClusterFound`).

- [ ] **Step 3: Switch `TurretTracking` to `TurretVision("RED")`**

  Keep the existing `turret.track(bearing)` call for now, but only call it when `pollFresh()` returns non-null, and remember the last non-null detection time. Add telemetry: `Vision FPS` (`getFps()`), `Loop Hz` (1 / loop time), `Frame age ms` (`(System.nanoTime() - det.frameAcquisitionNanoTime) / 1e6`), `Since seen ms`.

- [ ] **Step 4: Build**

  Run: `./gradlew :TeamCode:assembleDebug`
  Expected: `BUILD SUCCESSFUL`

- [ ] **Step 5: Robot check (turret motor unplugged or robot on blocks)**

  Run "Turret Tracking". Spin the robot by hand at driving speed with the tag in view. Pass: `Since seen ms` stays under 100 while spinning. Record `Vision FPS`, `Loop Hz` and `Frame age ms` in the commit message. If the image is too dark to detect when still, raise `CAMERA_EXPOSURE_MS` one step at a time (max 5). If `Frame age ms` is negative or above 500, note it: Task 4 handles it with the fallback.

- [ ] **Step 6: Commit**

```bash
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretVision.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretConstants.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/TurretTracking.java
git commit -m "turret: manual exposure, fresh detections, vision telemetry"
```

---

### Task 2: Pure aim math and history buffer, with tests

**Files:**
- Create: `helpers/TurretMath.java`, `helpers/AngleHistory.java`
- Modify: `helpers/TurretConstants.java`
- Modify: `TeamCode/build.gradle` (add `testImplementation 'junit:junit:4.13.2'` to `dependencies`)
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/TurretMathTest.java`, `.../AngleHistoryTest.java`

**Interfaces:**
- Produces (all in `TurretMath`, static):
  - `double fieldAimDeg(double headingDeg, double turretDeg, double bearingDeg)` = `HEADING_SIGN*heading + turret + BEARING_SIGN*bearing + BEARING_OFFSET_DEG`
  - `double turretTargetDeg(double fieldAimDeg, double headingDeg)` = `fieldAim - HEADING_SIGN*heading`
  - `double wrapIntoLimits(double targetDeg, double currentDeg, double minDeg, double maxDeg)`
  - `double holdPower(double errorDeg, double measuredVelDegPerSec, double targetVelDegPerSec)`
- Produces (`AngleHistory`):
  - `AngleHistory(int capacity)`
  - `void add(long nanos, double turretDeg, double headingDeg)`
  - `double[] at(long nanos)` returns `{turretDeg, headingDeg}`, or null when empty
- Constants added: `HEADING_SIGN = 1.0`, `BEARING_SIGN = 1.0`, `kV = 0.0009`. Changed: `kD = 0.001`, `ANGLE_TOLERANCE_DEG = 0.5`, `MAX_TRACK_POWER = 0.8`. (`kV` is 1 / free speed: 435 rpm / 2.4 = 1087 deg/s.)

- [ ] **Step 1: Write the failing tests**

```java
public class TurretMathTest {
    @Before public void gains() {
        TurretConstants.kP = 0.02; TurretConstants.kD = 0.001;
        TurretConstants.kV = 0.0009; TurretConstants.kS = 0.07;
        TurretConstants.ANGLE_TOLERANCE_DEG = 0.5; TurretConstants.MAX_TRACK_POWER = 0.8;
        TurretConstants.HEADING_SIGN = 1; TurretConstants.BEARING_SIGN = 1;
        TurretConstants.BEARING_OFFSET_DEG = 0;
    }
    @Test public void aimRoundTrip() {
        assertEquals(45, TurretMath.fieldAimDeg(30, 10, 5), 1e-9);
        assertEquals(-5, TurretMath.turretTargetDeg(45, 50), 1e-9);
    }
    @Test public void wrapUsesEquivalentAngleInsideLimits() {
        assertEquals(-90, TurretMath.wrapIntoLimits(270, 0, -135, 180), 1e-9);
        assertEquals(100, TurretMath.wrapIntoLimits(100, 0, -135, 180), 1e-9);
    }
    @Test public void wrapClampsToNearerLimitInDeadZone() {
        assertEquals(180, TurretMath.wrapIntoLimits(-170, 0, -135, 180), 1e-9);
        assertEquals(-135, TurretMath.wrapIntoLimits(-140, 0, -135, 180), 1e-9);
    }
    @Test public void holdPowerTerms() {
        assertEquals(0.27, TurretMath.holdPower(10, 0, 0), 1e-9);     // kP*10 + kS
        assertEquals(0.004, TurretMath.holdPower(0.2, 0, 0), 1e-9);   // inside tolerance: no kS
        assertEquals(-0.57, TurretMath.holdPower(0, 0, -300), 1e-9);  // (kD + kV) * -300
        assertEquals(0.8, TurretMath.holdPower(100, 0, 0), 1e-9);     // clipped
    }
}

public class AngleHistoryTest {
    @Test public void emptyReturnsNull() { assertNull(new AngleHistory(8).at(0)); }
    @Test public void interpolatesAndClamps() {
        AngleHistory h = new AngleHistory(8);
        h.add(0, 0, 0); h.add(10_000_000L, 10, 20);
        assertArrayEquals(new double[]{5, 10}, h.at(5_000_000L), 1e-9);
        assertArrayEquals(new double[]{0, 0}, h.at(-1), 1e-9);
        assertArrayEquals(new double[]{10, 20}, h.at(99_000_000L), 1e-9);
    }
    @Test public void overwritesOldestWhenFull() {
        AngleHistory h = new AngleHistory(2);
        h.add(0, 0, 0); h.add(10, 1, 1); h.add(20, 2, 2);
        assertArrayEquals(new double[]{1, 1}, h.at(0), 1e-9);
    }
}
```

- [ ] **Step 2: Run to verify they fail**

  Run: `./gradlew :TeamCode:testDebugUnitTest --tests '*TurretMathTest' --tests '*AngleHistoryTest'`
  Expected: compilation failure, `TurretMath` and `AngleHistory` not found.

- [ ] **Step 3: Implement both classes and the constants**

  `wrapIntoLimits`: among `targetDeg + 360*k`, if any lie in `[min, max]`, return the one closest to `currentDeg`. Otherwise return whichever limit has the smaller circular distance to the target.

  `holdPower`:
  ```
  p = kP*error + kD*(targetVel - measuredVel) + kV*targetVel
  if |error| > ANGLE_TOLERANCE_DEG: p += kS * signum(error)
  return clip(p, -MAX_TRACK_POWER, MAX_TRACK_POWER)
  ```

  `AngleHistory`: fixed-size ring buffer, linear interpolation between the two samples around `nanos`, clamped to the oldest and newest sample.

- [ ] **Step 4: Run to verify they pass**

  Same command. Expected: `BUILD SUCCESSFUL`, 7 tests passed.

- [ ] **Step 5: Commit**

```bash
git add TeamCode/build.gradle TeamCode/src/test TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretMath.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/AngleHistory.java TeamCode/src/main/java/org/firstinspires/ftc/teamcode/helpers/TurretConstants.java
git commit -m "turret: aim math and angle history with unit tests"
```

---

### Task 3: Encoder position loop on the turret

**Files:**
- Modify: `helpers/Turret.java`
- Modify: `helpers/RobotHardware.java` (bulk caching helpers)
- Modify: `teleop/TeleMain.java` (becomes the encoder-only tuning opmode)

**Interfaces:**
- Consumes: `TurretMath.wrapIntoLimits`, `TurretMath.holdPower`
- Produces:
  - `Turret.holdAngle(double targetDeg, double targetVelDegPerSec)`
  - `Turret.getVelocityDegPerSec()` = `motor.getVelocity() / TICKS_PER_DEGREE`
  - `RobotHardware.enableManualBulkCaching()`, `RobotHardware.clearBulkCache()`
- Removes: `Turret.track(double)`, the `lastError`/`dTerm`/`timer` fields, `resetPd()`, `TurretConstants.TRACK_SIGN`

- [ ] **Step 1: Split `applyPower` in `Turret`**

  Add `private void applyCommanded(double commanded)` holding the current limit check and `motor.setPower`. `applyPower(requested)` becomes `applyCommanded(requested * POWER_SIGN)`. Positive `commanded` must mean turret degrees increase; that is what the existing limit check already assumes.

- [ ] **Step 2: Implement `holdAngle`**

  `target = wrapIntoLimits(targetDeg, getDegrees(), MIN_LIMIT_DEG, MAX_LIMIT_DEG)`, then `applyCommanded(holdPower(target - getDegrees(), getVelocityDegPerSec(), targetVelDegPerSec))`. Delete `track` and its state. `TurretTracking` and `AllianceTeleOp` still call `track` and use `TRACK_SIGN`; in this task change both calls to `turret.holdAngle(turret.getDegrees() + bearing, 0)` and delete their B-flip code and `Track Sign` telemetry lines so everything compiles (Tasks 4 and 5 replace these calls).

- [ ] **Step 3: Bulk caching in `RobotHardware`**

  `enableManualBulkCaching()` sets every `LynxModule` to `BulkCachingMode.MANUAL`; `clearBulkCache()` calls `clearBulkCache()` on each. Do not call `enableManualBulkCaching()` from `init()`: the Pedro autos share this class and never clear the cache. Pattern: `samples/ConceptMotorBulkRead.java:184-195`.

- [ ] **Step 4: Turn `TeleMain` into a step-response tuner**

  Enable manual bulk caching and clear it at the top of each loop. Gamepad 1: dpad left sets target -45, dpad up sets 0, dpad right sets +45; every loop call `turret.holdAngle(target, 0)`. Move the kP/kD/kS tuning buttons from `TurretTracking.updateTuning` here unchanged, minus the B flip. Telemetry: target, angle, error, power, gains, loop Hz.

- [ ] **Step 5: Build, then tune on the robot**

  Run: `./gradlew :TeamCode:assembleDebug`. Expected: `BUILD SUCCESSFUL`.

  On the robot, first press dpad right with a hand near the stop button. If the turret runs away from +45 instead of toward it, the motor power and encoder disagree in direction: fix the wiring or motor direction, do not patch signs in code. Then raise `kP` until a 45 degree step overshoots, back off 20 percent, raise `kD` until the overshoot is gone. Pass: 45 degree step settles within 1 degree in under 0.4 s with no buzzing at rest. Copy the final gains into `TurretConstants`.

- [ ] **Step 6: Commit**

```bash
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode
git commit -m "turret: encoder position loop with velocity feedforward"
```

---

### Task 4: Heading-compensated tracker

**Files:**
- Create: `helpers/TurretTracker.java`
- Modify: `helpers/TurretConstants.java`
- Modify: `teleop/TurretTracking.java`

**Interfaces:**
- Consumes: `TurretVision` (Task 1), `TurretMath`, `AngleHistory` (Task 2), `Turret.holdAngle` (Task 3)
- Produces:
  - `TurretTracker(HardwareMap hardwareMap, Turret turret, String alliancePrefix)`
  - `void update()` call once per loop while tracking
  - `void reset()` drops the current aim
  - `boolean hasAim()`, `void addTelemetry(Telemetry telemetry)`, `void close()`
- Constants added: `CAMERA_LATENCY_FALLBACK_SEC = 0.06`, `AIM_FILTER_ALPHA = 0.5`

- [ ] **Step 1: Implement `TurretTracker`**

  Constructor: create `TurretVision`, `new AngleHistory(64)`, and get `GoBildaPinpointDriver` named `pinpoint` inside a try/catch; on failure keep it null.

  `update()`, in this order:
  1. If the Pinpoint is present: `pinpoint.update()`, `heading = getHeading(UnnormalizedAngleUnit.DEGREES)`, `headingVel = getHeadingVelocity(UnnormalizedAngleUnit.DEGREES)`. Otherwise both are 0.
  2. `now = System.nanoTime()`; `history.add(now, turret.getDegrees(), heading)`.
  3. `vision.configureCameraIfReady()`; `det = vision.pollFresh()`.
  4. If `det != null`: `t = det.frameAcquisitionNanoTime`; if `now - t` is negative or above 0.5 s, use `t = now - CAMERA_LATENCY_FALLBACK_SEC * 1e9`. `s = history.at(t)`; `measured = fieldAimDeg(s[1], s[0], det.ftcPose.bearing)`. First measurement sets `fieldAim = measured`; later ones do `fieldAim += AIM_FILTER_ALPHA * (measured - fieldAim)`.
  5. If there is an aim: `turret.holdAngle(turretTargetDeg(fieldAim, heading), -HEADING_SIGN * headingVel)`. Otherwise `turret.stop()`.

  The aim is never dropped on a missed frame; only `reset()` clears it.

  `addTelemetry`: has aim, ms since last seen, frame age ms, vision FPS, heading, heading rate, and `PINPOINT MISSING - vision only` when it is null.

- [ ] **Step 2: Rewrite the `TurretTracking` loop around it**

  Enable manual bulk caching and clear it each loop. Replace vision and `holdAngle` calls with `tracker.update()` and `tracker.addTelemetry(telemetry)`. Keep the intake/shooter block. Move the gain buttons to match `TeleMain` (no B flip). Close with `tracker.close()` in `finally`.

- [ ] **Step 3: Build**

  Run: `./gradlew :TeamCode:assembleDebug`. Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 4: Robot checks, in order**

  1. Robot still, tag in view: turret centers on the tag and sits quiet. If it drives away from the tag, flip `BEARING_SIGN`.
  2. Acquire the tag, cover it, rotate the robot by hand about 45 degrees: the turret should keep pointing at the same spot in the room. If it turns the same way as the robot and ends up about 90 degrees off, flip `HEADING_SIGN`.
  3. Uncover the tag and spin the robot under power: the tag stays in view and `Since seen ms` stays low. If the turret lags the spin raise `kV`; if it leads, lower it.
  4. Rotate the robot until the aim passes a soft limit: the turret stops at the limit or swings round to the equivalent angle, and never pushes against the limit.
  5. Unplug the Pinpoint and restart: telemetry shows `PINPOINT MISSING` and the turret still tracks a still robot.

- [ ] **Step 5: Commit**

```bash
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode
git commit -m "turret: field-aim tracker with Pinpoint heading feedforward"
```

---

### Task 5: Use the tracker in the alliance TeleOps

**Files:**
- Modify: `teleop/AllianceTeleOp.java`

**Interfaces:**
- Consumes: `TurretTracker` (Task 4), `RobotHardware.enableManualBulkCaching()` / `clearBulkCache()` (Task 3)

- [ ] **Step 1: Replace vision and tracking in `AllianceTeleOp`**

  Delete the `aprilTag` / `visionPortal` fields and setup, `findTarget`, and the `TRACK_SIGN` flip on gamepad 2 B. Construct `new TurretTracker(hardwareMap, turret, alliance)`. Enable manual bulk caching after `robot.init()` and clear it at the top of the loop. In the loop: MANUAL mode calls `turret.manual(input)` as today; TRACKING mode calls `tracker.update()`. When Y switches MANUAL to TRACKING, call `tracker.reset()`. Replace the target lines in `addTelemetry` with `tracker.addTelemetry(telemetry)`. Call `tracker.close()` in `finally`. Update the class comment for gamepad 2.

- [ ] **Step 2: Build and run the unit tests**

  Run: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
  Expected: `BUILD SUCCESSFUL`, 7 tests passed.

- [ ] **Step 3: Robot check**

  Run "Tele Red" and "Tele Blue". Drive, strafe and spin at match speed: the turret stays on its own alliance cluster. Point the turret elsewhere in MANUAL, press Y: it must not jump back to the pre-manual direction; it waits for the tag, then tracks.

- [ ] **Step 4: Commit**

```bash
git add TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/AllianceTeleOp.java
git commit -m "teleop: alliance opmodes use TurretTracker"
```
