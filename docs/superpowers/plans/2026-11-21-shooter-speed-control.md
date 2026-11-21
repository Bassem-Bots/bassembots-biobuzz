# Shooter Speed Control Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Make every shot leave the flywheel at the same, chosen speed, whatever the battery voltage, and let that speed follow the distance to the goal tags.

**Architecture:** The flywheel motor runs under the hub's built-in velocity PIDF, so it holds a target RPM instead of a fixed power. The flywheel stays spinning between shots and its target ramps up at start to limit battery sag. The transfer (ball feeder) is gated: it only runs while the measured speed is on target, so a second ball waits until the flywheel has recovered. Target RPM comes from a distance table keyed on the camera's range to the tag cluster, plus a driver trim.

**Tech Stack:** FTC SDK 12.0.0 (`DcMotorEx.setVelocity`, `setVelocityPIDFCoefficients`), Java 8 source level, JUnit 4.

**Spec:** None. The Requirements section below is the spec.

All paths are relative to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/` unless they start with `TeamCode/` or `docs/`. Work on the existing branch `turret-tracking-while-moving`.

## Requirements (from the team, 2026-11-21)

Reported on the robot:

1. The flywheel takes a long time to reach speed, and battery voltage drops to about 9 V when it starts.
2. Shot speed is hit or miss.
3. When two balls go in, the first gets full power and the second gets less.

Asked for:

4. Speed held by PIDF so a low battery still gives the right speed.
5. The ball feeder must be blocked in code until the flywheel is up to speed.
6. Use the apparent size of the goal tags (distance) to choose the flywheel speed.

Facts confirmed by the team:

- Flywheel motor: goBILDA 6000 RPM, no gearbox, 28 encoder counts per turn, belted 3:1 up to the flywheel.
- The motor's encoder is readable through `DcMotorEx` (the code must switch from `DcMotor`).
- While the intake trigger is held and not shooting, only the intake runs. The transfer runs only when feeding a shot.

Why each problem happens today (`helpers/IntakeShooter.java`): the flywheel is set to a fixed 85% power and to 0 whenever the trigger is released, so every shot starts from rest (1); speed is never measured, only waited for 0.8 s (2); and the feeder keeps running after the first ball slows the wheel (3).

## Global Constraints

- All speeds are **motor** RPM, not flywheel RPM. Motor ticks per second = RPM x 28 / 60.
- Hardware map names do not change.
- Every tunable value lives in `config/ShooterConfig.java` with a comment above it.
- `ShooterMath` and `ShooterLogic` must not import `android.*` or `com.qualcomm.*`.
- The autonomous opmodes must still build; they use `RobotHardware` but not `IntakeShooter`.
- Check for every task: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug` ends with `BUILD SUCCESSFUL`.

## Review Focus

1. No speed reading (encoder cable out, or encoder counting backwards): velocity control would run the motor flat out and never report ready. Expected: flywheel stops and telemetry says `NO SPEED READING`. Pinned by `noSpeedReading` tests in Task 1 and wired in Task 2.
2. Target speed the motor cannot reach on a low battery: feeder never opens. Expected: telemetry says the flywheel is below target and tells the driver to lower the RPM. Pinned by the Task 2 robot check.
3. Goal tag not visible: the speed holds the last distance-based value, or the default if no tag was ever seen. Pinned by a test in Task 4.
4. Distance outside the table: speed clamps to the nearest end, never extrapolates. Pinned by `rpmForRange` tests in Task 1.
5. Driver releases the feed trigger mid-recovery: feeder stays shut and the flywheel keeps spinning. Pinned by `ShooterLogic` tests in Task 3.

---

### Task 1: Shooter math and settings

**Files:**
- Modify: `config/ShooterConfig.java`
- Create: `helpers/ShooterMath.java`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/ShooterMathTest.java`

**Interfaces:**
- Produces in `ShooterConfig` (final unless marked tunable):
  - `double SHOOTER_TICKS_PER_REV = 28.0`, `double SHOOTER_FREE_RPM = 6000.0`
  - tunable: `DEFAULT_SHOOT_RPM = 4000`, `RPM_STEP = 100`, `MIN_SHOOT_RPM = 1000`, `MAX_SHOOT_RPM = 5400`
  - tunable: `SPINUP_RPM_PER_SEC = 8000`, `READY_TOLERANCE_RPM = 100`, `READY_HOLD_SEC = 0.10`, `NO_READING_SEC = 1.0`
  - tunable PIDF: `SHOOTER_KF = 11.7` (32767 / 2800 ticks per second at free speed), `SHOOTER_KP = 1.2`, `SHOOTER_KI = 0.12`, `SHOOTER_KD = 0.0`
  - tunable: `USE_RANGE_FOR_SPEED = false`, `double[] RANGE_TABLE_IN = {40, 80, 120}`, `double[] RANGE_TABLE_RPM = {3200, 3800, 4400}` (comment: placeholder values, not calibrated)
  - tunable: `TRANSFER_RUNS_WHILE_INTAKING = false`
  - kept: `INTAKE_POWER`, `TRANSFER_POWER`
  - removed in Task 3, not here: `SHOOTER_POWER`, `SHOOTER_POWER_STEP`, `MIN_SHOOTER_POWER`, `SPINUP_SECONDS`
- Produces in `ShooterMath` (all static):
  - `double rpmToTicksPerSec(double rpm)`, `double ticksPerSecToRpm(double ticksPerSec)`
  - `double rpmForRange(double rangeIn, double[] rangesIn, double[] rpms)`
  - `double rampToward(double commandRpm, double targetRpm, double dtSec)`
  - `boolean withinTolerance(double targetRpm, double measuredRpm)`
  - `boolean noSpeedReading(double commandRpm, double measuredRpm, double secondsCommanded)`

- [ ] **Step 1: Commit the uncommitted camera work first**

```bash
git add TeamCode/src docs/superpowers/plans/2026-11-21-shooter-speed-control.md
git commit -m "camera: Camera Check opmode, picture diagnostics, SCORING-only target, test alliance setting"
```

- [ ] **Step 2: Write the failing tests**

```java
public class ShooterMathTest {
    private static final double[] IN = {40, 80, 120};
    private static final double[] RPM = {3200, 3800, 4400};

    @Before public void settings() {
        ShooterConfig.SPINUP_RPM_PER_SEC = 8000;
        ShooterConfig.READY_TOLERANCE_RPM = 100;
        ShooterConfig.NO_READING_SEC = 1.0;
    }
    @Test public void convertsBetweenRpmAndTicks() {
        assertEquals(2800, ShooterMath.rpmToTicksPerSec(6000), 1e-9);
        assertEquals(3000, ShooterMath.ticksPerSecToRpm(1400), 1e-9);
    }
    @Test public void rangeTableInterpolates() {
        assertEquals(3500, ShooterMath.rpmForRange(60, IN, RPM), 1e-9);
        assertEquals(3800, ShooterMath.rpmForRange(80, IN, RPM), 1e-9);
    }
    @Test public void rangeTableClampsOutsideItsEnds() {
        assertEquals(3200, ShooterMath.rpmForRange(20, IN, RPM), 1e-9);
        assertEquals(4400, ShooterMath.rpmForRange(200, IN, RPM), 1e-9);
    }
    @Test public void rampRisesAtTheLimitAndDropsAtOnce() {
        assertEquals(2000, ShooterMath.rampToward(0, 4000, 0.25), 1e-9);
        assertEquals(4000, ShooterMath.rampToward(3900, 4000, 0.25), 1e-9);
        assertEquals(3000, ShooterMath.rampToward(4000, 3000, 0.01), 1e-9);
    }
    @Test public void readyOnlyInsideTolerance() {
        assertTrue(ShooterMath.withinTolerance(4000, 3920));
        assertFalse(ShooterMath.withinTolerance(4000, 3880));
        assertFalse(ShooterMath.withinTolerance(0, 0));
    }
    @Test public void noReadingMeansCommandedButNotTurningForward() {
        assertTrue(ShooterMath.noSpeedReading(4000, 0, 1.2));
        assertTrue(ShooterMath.noSpeedReading(4000, -800, 1.2));   // encoder backwards
        assertFalse(ShooterMath.noSpeedReading(4000, 0, 0.5));     // still starting
        assertFalse(ShooterMath.noSpeedReading(4000, 3000, 5));
        assertFalse(ShooterMath.noSpeedReading(0, 0, 5));
    }
}
```

- [ ] **Step 3: Run to verify they fail**

Run: `./gradlew :TeamCode:testDebugUnitTest --tests '*ShooterMathTest'`
Expected: compilation failure, `ShooterMath` not found.

- [ ] **Step 4: Add the settings and implement `ShooterMath`**

  `rpmForRange`: linear interpolation between neighbouring table rows; below the first row return the first RPM, above the last return the last. `noSpeedReading`: true when `commandRpm >= 500`, `measuredRpm < 50` and `secondsCommanded >= NO_READING_SEC`.

- [ ] **Step 5: Run to verify they pass**

Run: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
Expected: `BUILD SUCCESSFUL`, 21 tests passed (15 existing plus 6 new).

- [ ] **Step 6: Commit**

```bash
git add TeamCode/src
git commit -m "shooter: speed settings and math with unit tests"
```

---

### Task 2: Flywheel under velocity PIDF, with a tuner opmode

**Files:**
- Create: `helpers/Flywheel.java`, `teleop/ShooterTuner.java`
- Modify: `helpers/RobotHardware.java` (`shooterMotor` becomes `DcMotorEx`; `init()` does not set its run mode)

**Interfaces:**
- Consumes: `ShooterMath` and `ShooterConfig` from Task 1.
- Produces:
  - `Flywheel(DcMotorEx motor)`: sets `RUN_USING_ENCODER`, zero-power behaviour `FLOAT`, and the PIDF from `ShooterConfig`
  - `void setOn(boolean on)`, `boolean isOn()`
  - `void setTargetRpm(double rpm)` (clipped to `MIN_SHOOT_RPM..MAX_SHOOT_RPM`), `double getTargetRpm()`
  - `void update()`: call every loop
  - `double getRpm()`, `boolean isReady()`, `boolean hasFault()`
  - `void applyPidf()`: re-sends the PIDF from `ShooterConfig` (for live tuning)
  - `void stop()`, `void addTelemetry(Telemetry telemetry)`

- [ ] **Step 1: Implement `Flywheel`**

  `update()`, in order:
  1. `dt` since the last call; `measured = ticksPerSecToRpm(motor.getVelocity())`.
  2. `command = on ? rampToward(command, target, dt) : 0`.
  3. Track seconds since `command` last rose above 500. If `noSpeedReading(command, measured, thatTime)`: set `fault`, set `on = false`, `command = 0`.
  4. `motor.setVelocity(rpmToTicksPerSec(command))`.
  5. Ready when `on`, `command == target`, and `withinTolerance(target, measured)` has held for `READY_HOLD_SEC`.

  `setOn(true)` clears `fault`. `addTelemetry`: `Flywheel` line `OFF` / `SPINNING UP` / `READY` / `RECOVERING`, target and measured RPM, and on fault the line `NO SPEED READING: check the shooter encoder cable is in the same port as the motor`. If on and not ready for more than 2 s with `command == target`, add `Below target: lower the RPM or change the battery`.

- [ ] **Step 2: Implement `ShooterTuner` (`@TeleOp(name = "Shooter Tuner")`)**

  Uses `RobotHardware` with manual bulk caching, `Flywheel`, the intake and transfer motors, and a `TurretVision` for `DriverConfig.TEST_ALLIANCE` (camera only; the turret does not move). Gamepad 1: B toggles the flywheel; dpad up/down changes target by `RPM_STEP`; hold RT runs intake and transfer **only while `flywheel.isReady()`**; Y/A changes `SHOOTER_KP` by 0.2; RB/LB changes `SHOOTER_KF` by 0.2, each followed by `applyPidf()`. Telemetry: `flywheel.addTelemetry`, battery voltage (`hardwareMap.voltageSensor.iterator().next().getVoltage()`), lowest battery voltage seen since start, seconds from flywheel-on to first ready, kP and kF, and `Range to tag` in inches from the newest detection (or `no tag`).

- [ ] **Step 3: Build**

Run: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
Expected: `BUILD SUCCESSFUL`.

- [ ] **Step 4: Robot check (the team runs this)**

  1. Run Shooter Tuner, press B. Pass: measured RPM climbs to the target and `READY` appears. If `NO SPEED READING` appears, fix the encoder cable before anything else.
  2. Note `lowest battery voltage` and `seconds to ready`. If voltage still drops below 10 V, lower `SPINUP_RPM_PER_SEC`.
  3. Tune: if measured RPM sits below target, raise kF; if it recovers slowly after a ball, raise kP; if it oscillates, lower kP. Copy the final numbers into `ShooterConfig`.
  4. Feed two balls with RT held. Pass: the second ball waits until `READY` returns, and both land in about the same place.
  5. Repeat step 4 on a battery below 12.5 V. Pass: same landing spot.

- [ ] **Step 5: Commit**

```bash
git add TeamCode/src
git commit -m "shooter: flywheel velocity PIDF, spin-up ramp, encoder fault check, Shooter Tuner opmode"
```

---

### Task 3: Feeder gate in the intake/shooter logic

**Files:**
- Create: `helpers/ShooterLogic.java`
- Modify: `helpers/IntakeShooter.java`, `teleop/AllianceTeleOp.java`, `teleop/TurretTracking.java`, `config/ShooterConfig.java`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/ShooterLogicTest.java`

**Interfaces:**
- Consumes: `Flywheel` from Task 2.
- Produces:
  - `ShooterLogic.State { IDLE, INTAKING, WAITING_FOR_SPEED, FEEDING, REVERSING }`
  - `static State ShooterLogic.decide(boolean feedHeld, boolean reverseHeld, boolean intakeHeld, boolean flywheelReady)`
  - `static double ShooterLogic.intakePower(State state)`, `static double ShooterLogic.transferPower(State state)`
  - `IntakeShooter(Flywheel flywheel, DcMotor intake, DcMotor transfer)`
  - `void IntakeShooter.update(boolean intakeHeld, boolean feedHeld, boolean reverseHeld)`
  - `ShooterLogic.State IntakeShooter.getState()`, `void IntakeShooter.stop()`
- Removes: `IntakeShooter.State`, `getShooterPower`, `setShooterPower`, and from `ShooterConfig`: `SHOOTER_POWER`, `SHOOTER_POWER_STEP`, `MIN_SHOOTER_POWER`, `SPINUP_SECONDS`

- [ ] **Step 1: Write the failing tests**

```java
public class ShooterLogicTest {
    @Before public void settings() {
        ShooterConfig.INTAKE_POWER = 1.0;
        ShooterConfig.TRANSFER_POWER = 1.0;
        ShooterConfig.TRANSFER_RUNS_WHILE_INTAKING = false;
    }
    @Test public void feedWaitsUntilFlywheelIsReady() {
        assertEquals(State.WAITING_FOR_SPEED, ShooterLogic.decide(true, false, false, false));
        assertEquals(State.FEEDING, ShooterLogic.decide(true, false, false, true));
    }
    @Test public void feedBeatsReverseBeatsIntake() {
        assertEquals(State.FEEDING, ShooterLogic.decide(true, true, true, true));
        assertEquals(State.REVERSING, ShooterLogic.decide(false, true, true, true));
        assertEquals(State.INTAKING, ShooterLogic.decide(false, false, true, true));
        assertEquals(State.IDLE, ShooterLogic.decide(false, false, false, true));
    }
    @Test public void transferOnlyRunsForwardWhenFeeding() {
        assertEquals(1.0, ShooterLogic.transferPower(State.FEEDING), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.WAITING_FOR_SPEED), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.INTAKING), 1e-9);
        assertEquals(0.0, ShooterLogic.transferPower(State.IDLE), 1e-9);
        assertEquals(-1.0, ShooterLogic.transferPower(State.REVERSING), 1e-9);
    }
    @Test public void transferCanBeAllowedWhileIntaking() {
        ShooterConfig.TRANSFER_RUNS_WHILE_INTAKING = true;
        assertEquals(1.0, ShooterLogic.transferPower(State.INTAKING), 1e-9);
    }
    @Test public void intakeRunsWhenIntakingOrFeeding() {
        assertEquals(1.0, ShooterLogic.intakePower(State.INTAKING), 1e-9);
        assertEquals(1.0, ShooterLogic.intakePower(State.FEEDING), 1e-9);
        assertEquals(0.0, ShooterLogic.intakePower(State.WAITING_FOR_SPEED), 1e-9);
        assertEquals(-1.0, ShooterLogic.intakePower(State.REVERSING), 1e-9);
    }
}
```

- [ ] **Step 2: Run to verify they fail**

Run: `./gradlew :TeamCode:testDebugUnitTest --tests '*ShooterLogicTest'`
Expected: compilation failure, `ShooterLogic` not found.

- [ ] **Step 3: Implement `ShooterLogic` and rewrite `IntakeShooter`**

  `IntakeShooter.update`: if `feedHeld`, call `flywheel.setOn(true)`. Call `flywheel.update()`. `state = decide(feedHeld, reverseHeld, intakeHeld, flywheel.isReady())`. Set intake and transfer powers from `ShooterLogic`. It never turns the flywheel off; only the driver's toggle and `stop()` do. `stop()` stops all three.

- [ ] **Step 4: Update the two opmodes**

  Both construct `new Flywheel(robot.shooterMotor)` and pass it to `IntakeShooter`. In both, gamepad 1 **B** toggles the flywheel (`flywheel.setOn(!flywheel.isOn())`). In `TurretTracking`, B currently forgets the target; move "forget target" to the **back** button. Gamepad 1 dpad up/down changes a `rpmTrim` field by `RPM_STEP` (replacing shooter power percent); each loop call `flywheel.setTargetRpm(ShooterConfig.DEFAULT_SHOOT_RPM + rpmTrim)`. Replace the shooter-power telemetry with `flywheel.addTelemetry(telemetry)` and an `RPM trim` line. In `AllianceTeleOp.updateIntakeServos`, servos follow `ShooterLogic.intakePower(state)`. Update both class header comments.

- [ ] **Step 5: Remove the four old settings from `ShooterConfig`; run tests and build**

Run: `grep -rn "SHOOTER_POWER\|SPINUP_SECONDS\|getShooterPower\|setShooterPower" TeamCode/src` then `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
Expected: grep prints nothing; `BUILD SUCCESSFUL`, 26 tests passed.

- [ ] **Step 6: Robot check (the team runs this)**

  Run Tele Blue. Hold LT: intake and servos run, transfer does not. Hold RT from a stopped flywheel: state shows `WAITING_FOR_SPEED`, then `FEEDING`; the flywheel keeps spinning after RT is released. Press B: flywheel coasts down.

- [ ] **Step 7: Commit**

```bash
git add TeamCode/src
git commit -m "shooter: feed only when the flywheel is at speed, flywheel stays spinning, B toggles it"
```

---

### Task 4: Speed from distance to the goal

**Files:**
- Modify: `helpers/TurretTracker.java`, `helpers/ShooterMath.java`, `teleop/AllianceTeleOp.java`, `teleop/TurretTracking.java`
- Test: `TeamCode/src/test/java/org/firstinspires/ftc/teamcode/helpers/ShooterMathTest.java`

**Interfaces:**
- Consumes: `ShooterMath.rpmForRange` (Task 1), `Flywheel.setTargetRpm` (Task 2), `rpmTrim` handling (Task 3).
- Produces:
  - `boolean TurretTracker.hasRange()`: true once any tracked detection has been seen; `reset()` does not clear it
  - `double TurretTracker.getRangeIn()`: range of the newest tracked detection, in inches
  - `static double ShooterMath.targetRpm(boolean hasRange, double rangeIn, double trimRpm)`

- [ ] **Step 1: Write the failing test** (add to `ShooterMathTest`)

```java
@Test public void targetUsesTheDefaultUntilRangeModeIsOnAndATagWasSeen() {
    ShooterConfig.DEFAULT_SHOOT_RPM = 4000;
    ShooterConfig.RANGE_TABLE_IN = new double[]{40, 80, 120};
    ShooterConfig.RANGE_TABLE_RPM = new double[]{3200, 3800, 4400};

    ShooterConfig.USE_RANGE_FOR_SPEED = false;
    assertEquals(4100, ShooterMath.targetRpm(true, 60, 100), 1e-9);

    ShooterConfig.USE_RANGE_FOR_SPEED = true;
    assertEquals(4000, ShooterMath.targetRpm(false, 60, 0), 1e-9);   // no tag seen yet
    assertEquals(3500, ShooterMath.targetRpm(true, 60, 0), 1e-9);
    assertEquals(3400, ShooterMath.targetRpm(true, 60, -100), 1e-9); // driver trim
}
```

- [ ] **Step 2: Run to verify it fails**

Run: `./gradlew :TeamCode:testDebugUnitTest --tests '*ShooterMathTest'`
Expected: compilation failure, `targetRpm` not found.

- [ ] **Step 3: Implement `targetRpm`, the two tracker getters, and use them**

  In both opmodes replace `DEFAULT_SHOOT_RPM + rpmTrim` with `ShooterMath.targetRpm(tracker.hasRange(), tracker.getRangeIn(), rpmTrim)`. Because `getRangeIn()` keeps its last value, a lost tag holds the last distance-based speed. Add telemetry lines `Range to goal` (inches) and `Speed from` (`distance table` or `default`).

- [ ] **Step 4: Run tests and build**

Run: `./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug`
Expected: `BUILD SUCCESSFUL`, 27 tests passed.

- [ ] **Step 5: Field calibration (the team runs this)**

  With `USE_RANGE_FOR_SPEED = false`, run Tele Blue with the turret locked on. At three or more shooting distances, adjust the dpad until shots score, and write down `Range to goal` and the flywheel target RPM. Put the pairs, nearest first, into `RANGE_TABLE_IN` and `RANGE_TABLE_RPM`, set `USE_RANGE_FOR_SPEED = true`, rebuild, and check shots from distances between the calibrated ones.

- [ ] **Step 6: Commit**

```bash
git add TeamCode/src
git commit -m "shooter: flywheel speed from distance to the goal tags, with driver trim"
```
