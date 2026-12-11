# Turret Tracking (servo turret + Pedro Pathing)

Keeps a servo turret pointed at a field target (the up cell of your hive) using odometry.
Copy this one folder into your robot's code, fill in one config file, and tune with the included OpMode.

**Needs:** FTCLib (CommandOpMode), Pedro Pathing 3 (`com.pedropathing`), FTC Dashboard.
**Turret:** 1 or 2 position servos turning together, no encoder.

## Files

| File | You edit it? | What it does |
|---|---|---|
| `TurretConfig.java` | **YES** | Every robot-specific number (servos, angles, mounting, field points) |
| `TurretSetup.java` | **YES, one line** | Connects tracking to your Pedro localizer / follower |
| `TurretTracker.java` | no | The subsystem: tracks every loop, reset / swap cell / on-off |
| `TurretServos.java` | no | Drives the servos, limits, out-of-reach handling |
| `TurretAimMath.java` | no | The aiming math |
| `PoseSource.java`, `LocalizerPoseSource.java` | no | Reads pose + velocity from Pedro |
| `TurretTuner.java` | no | **Turret Tuner** OpMode, to calibrate everything |
| `TurretTrackingExample.java` | no | Minimal TeleOp showing how to add tracking |

## Setup: step by step

### Step 1: Copy the folder
1. Copy `turrettracking/` to `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/turrettracking/`.
2. If your package is different, fix the `package` line at the top of every file (Android Studio: Edit → Find → Replace in Files).

### Step 2: Connect your odometry (`TurretSetup.java`)
1. Change the `import ...pedro.Constants;` line to **your** Pedro Constants class.
2. Change the one `return` line to build **your** localizer or follower:
   - **Pedro Localizer:** `PoseSource.fromLocalizer(...)`. Tracking updates it every loop.
   - **Pedro Follower:** `PoseSource.fromFollower(...)`. You must call `follower.update()` every loop yourself.
3. Build (Build → Make Project). It must compile before going on.

### Step 3: Name the servos
On the Driver Hub, configure the turret servos as `turretL` / `turretR`, or change `LEFT_SERVO` / `RIGHT_SERVO` in `TurretConfig`.
- **One servo:** set `RIGHT_SERVO = ""`.
- **Mirrored second servo:** set `RIGHT_INVERTED = true`.

### Step 4: Fill in what you can measure with a tape (`TurretConfig.java`)
- **`FACING_DEG`:** where the shooter points at turret 0, relative to the robot **front**. 0 = out the front, 180 = out the back.
- **`PIVOT_X / PIVOT_Y`:** the turret's rotation axis, measured from the robot center (the odometry point). +x forward, +y left.
- **Start poses:** where the reset puts the robot. `0, 0, 0` = the start spot is the origin.
- **Cell points:** the center of each cell, in the **same frame** as the start pose.
  - With a `0,0,0` start, read them with the Turret Tuner: put the robot on the start spot, reset, push it under each cell, and read **Pose**.
  - In that frame, +x is the way the robot front points at the start, and +y is the robot's left.

Leave the servo numbers for Step 5.

### Step 5: Calibrate with **Turret Tuner** (group "Turret")
Change the values live in **Dashboard → TurretConfig**, then copy the final numbers into `TurretConfig.java`. Dashboard changes are lost when the robot restarts.

Tracking **OFF** (Y):

1. **Direction:** press B (+1° steps). The turret must turn **CCW** (left, seen from above). If it turns CW, set `DIR = -1`.
2. **Center:** dpad L/R until the shooter points straight along `FACING_DEG`. That value is `CENTER_POS`.
3. **Hard stops:** step with X/B until a servo **buzzes**, note the "Servo pos", and step back right away. Do both ends.
   - If it stops stepping before it buzzes, raise `MANUAL_OVERTRAVEL_DEG`, or temporarily widen `MIN/MAX_DEG`.
4. **Range:** protractor the angle between the two stops.
   - `RANGE_DEG = that angle / (servo pos at one stop − servo pos at the other)`.
5. **Protractor check:** command +45° and −45° and measure. Both should read about 45°.
   - If both are off by the same %, fix `RANGE_DEG`.
   - If only one side is off, the turret or servo isn't linear. Fix that mechanically.
6. **Limits:** set `MIN_DEG / MAX_DEG` **3+ degrees inside** the stops. A stalled servo gets hot.

Tracking **ON** (Y):

7. **Tracking check (no field needed):** L-stick click places a test target 50 in straight out of the shooter. Put an object there, then turn and push the robot. The turret must stay on the object.
8. **Real target:** put the robot on the start spot, reset (R-stick click), and check it points at the up cell. A swaps cells.
9. **Calibration:** if it's **always** a bit left or right, adjust with X/B (0.5° steps) and copy the value to `RED_/BLUE_CALIBRATION_DEG`.
   - If it's right at one spot but off at another, calibration won't fix it. The cell point or `RANGE_DEG` is wrong.
10. **Lead (only for shooting while moving):** keep `ANGULAR_K` and `TRANSLATION_LEAD_TIME` at 0.
    - Raise in 0.01 steps **only** if the turret trails the target while spinning or strafing.
    - If it overshoots and swings back when the robot stops, lower it.

### Step 6: Add tracking to your TeleOp
Copy the five marked lines from `TurretTrackingExample.java`:
```java
private TurretTracker turret;                                            // 1. field

turret = new TurretTracker(hardwareMap, PoseSource.fromLocalizer(localizer)); // 2. in initialize()
boolean fromAuto = turret.useAutoPose();                                  // 3. Auto pose, else
if (!fromAuto) turret.resetToStart();                                     //    the start spot

if (resetPressed) turret.resetToStart();                                  // 4. in run(), buttons
if (swapPressed)  turret.swapCell();
if (togglePressed) turret.setEnabled(!turret.isEnabled());

turret.addTelemetry(telemetry);                                          // 5. optional
```
- It's a subsystem: tracking runs inside `super.run()`, so call `super.run()` in your `run()`.
- `turret.canShoot()` is true when it's tracking and the target is within reach. Use it to block shots.
- **Auto → TeleOp:** in Auto, call `turret.savePoseForTeleOp()` (every loop or at the end). TeleOp's `useAutoPose()` then starts from there.

### Step 7: Test
1. Reset on the start spot, then drive around. The turret should stay on the up cell.
2. A swaps the cell.
3. If something's wrong, check the table below.

## Troubleshooting

| What you see | Cause / fix |
|---|---|
| Turret only goes to center or a limit | `RANGE_DEG` wrong (limits too tight), or the target is in a different frame than the start pose |
| Points the wrong way / mirror image | `DIR` wrong, `FACING_DEG` wrong, or the cell's y sign flipped |
| Right at one spot, off at another | Wrong aim point or `RANGE_DEG`, not calibration |
| Always off by the same amount | `RED_/BLUE_CALIBRATION_DEG` |
| Overshoots while driving, swings back when stopped | Lead too high. Set `ANGULAR_K` / `TRANSLATION_LEAD_TIME` to 0 |
| Servo hot / buzzing | `MIN/MAX_DEG` past the hard stops. Move them 3+ deg inside |
| Pose wrong after a while | Odometry drift. Reset on the start spot (R-stick click) |
| "Pose" never changes | Using `fromFollower` but not calling `follower.update()` |

## Updating
When the package is improved, re-copy every file **except `TurretConfig.java` and `TurretSetup.java`**, so your numbers are kept.
