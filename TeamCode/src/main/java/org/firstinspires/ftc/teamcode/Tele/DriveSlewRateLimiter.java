package org.firstinspires.ftc.teamcode.Tele;

import com.acmerobotics.dashboard.config.Config;

import java.util.LinkedHashMap;
import java.util.Map;

/*
 * DRIVE SLEW RATE LIMITER for mecanum TeleOp  (v2)
 *
 * Sits between the gamepad and follower.setTeleOpDrive(...). It limits how fast the drive
 * command can change, so the robot ramps instead of jumping: less wheel slip, less tipping on hard
 * stops and reversals, smaller current spikes. CurrentLimitedDrivetrain still catches what's left.
 *
 * WHAT calculate() DOES, IN ORDER
 *   1. Stick shaping (optional, SHAPE_INPUTS): deadband + curve on the stick's LENGTH, not on each
 *      axis. Per-axis squaring bends the direction (stick at 2:1 forward:strafe becomes 4:1), and
 *      a per-axis deadband makes small diagonal moves snap to straight lines.
 *   2. Speed scale (setSpeedScale, for slow mode). Applied after shaping, so the deadband is the
 *      same size in slow mode, and toggling slow mode ramps instead of jerking.
 *   3. Slew limiting: translation (forward, strafe) as ONE vector, moved toward the target in a
 *      straight line; turn on its own.
 *
 * HOW THIS LINES UP WITH WHAT FRC / FTC TEAMS DO
 *   - WPILib's SlewRateLimiter has separate limits for the value going up and going down. For a
 *     drive, what matters is the SPEED going up or down, so here slowing (either direction) uses
 *     DECEL and speeding up uses ACCEL. A full reversal brakes to zero at the DECEL rate, then
 *     builds up at the ACCEL rate.
 *   - One limiter per axis makes a mecanum robot curve: the smaller axis reaches its target first.
 *     The stronger FRC drive code (254-style setpoint generators, field-relative accel limiters)
 *     limits translation as one 2D vector, as this class does. It works the same robot- or
 *     field-centric.
 *   - REV's MAXSwerve template slows direction changes at high speed but allows them at low speed,
 *     and brakes to a stop before reversing. The vector limit does both on its own: a direction
 *     change at low speed is a small change (fast), at full speed a big one (slower).
 *   - Robots with lifts/arms lower the acceleration limit while the mechanism is up (PathPlanner's
 *     setpoint generator takes extra limits for exactly this). Here: setAccelScale().
 *
 * TUNING  (times in seconds; 0 = no limit for that one)
 *   *_ACCEL_TIME : stopped -> full stick *_DECEL_TIME : full stick -> stopped
 *   - Teams typically land between 0.1 and 0.5 s. Use the longest your driver is happy with.
 *   - Keep DECEL shorter than ACCEL. A slow stop makes the robot feel like it "floats" after the
 *     stick is released. TRANSLATE_DECEL_TIME = 0 means "only limit speeding up".
 *   - Wheels spin / robot rocks on launch -> raise ACCEL.  Skids or rocks on stopping -> raise DECEL.
 *
 *   Tipping check (static estimate - leave margin). The robot tips when acceleration exceeds
 *       a_tip = 9.81 * d / h        [m/s^2]
 *       d = horizontal distance from the center of mass to the wheels it would tip over
 *       h = height of the center of mass above the floor
 *   so the ramp time in that direction should be at least  topSpeed / a_tip.
 *   Example, top speed 1.8 m/s:
 *       lift down (d 0.18 m, h 0.15 m): a_tip = 11.8 -> 0.15 s  (above tile grip: slides, won't tip)
 *       lift up   (d 0.18 m, h 0.40 m): a_tip =  4.4 -> 0.41 s  -> DECEL 0.20 s is too short.
 *       setAccelScale(0.4) while the lift is up: DECEL becomes 0.20 / 0.4 = 0.5 s, ACCEL 1.0 s.
 *
 * USAGE (TeleOp with Pedro)
 *   DriveSlewRateLimiter slew = new DriveSlewRateLimiter();
 *
 *   start():
 *       follower.startTeleopDrive();
 *       slew.reset();
 *   loop():
 *       slew.setSpeedScale(gamepad1.left_bumper ? 0.35 : 1.0);    // slow mode (optional)
 *       slew.setAccelScale(liftIsUp ? 0.4 : 1.0);                  // tall robot (optional, your own check)
 *       slew.calculate(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
 *       follower.setTeleOpDrive(slew.forward(), slew.strafe(), slew.turn(), true);
 *       follower.update();
 *
 *   - Keep your own sign convention; just pass the values through calculate().
 *   - If you already apply a deadband / curve to the sticks, leave SHAPE_INPUTS = false.
 *   - Not for path following. When the driver gets control back after a path or auto-align, call
 *     reset() (robot stopped) or reset(f, s, t) (robot still moving at that command).
 *   - If calculate() isn't called for a while, the first loop back counts as at most MAX_DT, so
 *     the command can't jump - but it carries on from the old value, so still call reset().
 *   - Telemetry: slew.debug() gives target vs output for tuning.
 */

/*

ISSUES:
LAGGG during turn
 */
@Config
public class DriveSlewRateLimiter {

    // ── Tunables (public static so FTC Dashboard can edit them if you add @Config) ──
    public static boolean ENABLED = true;               // false = no rate limiting
                                                        // (shaping and speed scale still apply)
    public static double TRANSLATE_ACCEL_TIME = 0.40;   // s, stopped -> full stick
    public static double TRANSLATE_DECEL_TIME = 0.10;   // s, full stick -> stopped
    public static double TURN_ACCEL_TIME = 0.25;        // s, no turn -> full turn
    public static double TURN_DECEL_TIME = 0.12;        // s, full turn -> no turn

    public static double MAX_DT = 0.1;   // s; a longer loop (init, GC pause) counts as this long,
                                         // so one slow loop can't let the command jump

    // Stick shaping (off by default - turn on if you don't already shape the sticks yourself)
    public static boolean SHAPE_INPUTS = false;
    public static double STICK_DEADBAND = 0.05;      // part of stick travel ignored around center
    public static double TRANSLATE_EXPONENT = 2.0;   // 1 = linear, 2 = squared (finer at low speed)
    public static double TURN_EXPONENT = 2.0;

    // ── State ──
    private final double[] drive = new double[2];        // {forward, strafe} being sent
    private final double[] rot = new double[1];          // {turn} being sent
    private final double[] driveTarget = new double[2];  // after shaping + speed scale
    private final double[] rotTarget = new double[1];

    private double translateSpeedScale = 1.0;
    private double turnSpeedScale = 1.0;
    private double accelScale = 1.0;

    private long lastNanos;
    private boolean hasLastTime = false;

    private static final double EPS = 1e-9;

    public DriveSlewRateLimiter() {
        reset();
    }

    // ── Main API ─────────────────────────────────────────────────────────────

    /** Call once per loop with the raw stick values. Read the result with forward()/strafe()/turn(). */
    public void calculate(double forward, double strafe, double turn) {
        long now = System.nanoTime();
        double dt = hasLastTime ? (now - lastNanos) / 1e9 : 0.0;
        lastNanos = now;
        hasLastTime = true;
        calculate(forward, strafe, turn, dt);
    }

    /** Same as calculate(f, s, t), but with the loop time given in seconds (handy for testing). */
    public void calculate(double forward, double strafe, double turn, double dtSeconds) {
        // 1. Stick shaping on the stick's length, so direction is kept.
        if (SHAPE_INPUTS) {
            double db = clamp(STICK_DEADBAND, 0.0, 0.95);
            double mag = Math.hypot(forward, strafe);
            double shaped = shape(mag, db, TRANSLATE_EXPONENT);
            if (mag > EPS) {
                forward *= shaped / mag;
                strafe *= shaped / mag;
            } else {
                forward = 0.0;
                strafe = 0.0;
            }
            turn = shape(turn, db, TURN_EXPONENT);
        }

        // 2. Speed scale (slow mode).
        driveTarget[0] = forward * translateSpeedScale;
        driveTarget[1] = strafe * translateSpeedScale;
        rotTarget[0] = turn * turnSpeedScale;

        if (!ENABLED) {                       // pass straight through, but keep state in sync
            drive[0] = driveTarget[0];        // so re-enabling never causes a jump
            drive[1] = driveTarget[1];
            rot[0] = rotTarget[0];
            return;
        }

        // 3. Slew limiting. accelScale stretches the translation ramps (tall-robot mode).
        double dt = clamp(dtSeconds, 0.0, MAX_DT);
        step(drive, driveTarget, TRANSLATE_ACCEL_TIME / accelScale, TRANSLATE_DECEL_TIME / accelScale, dt);
        step(rot, rotTarget, TURN_ACCEL_TIME, TURN_DECEL_TIME, dt);
    }

    /** Output forward power, after limiting. */
    public double forward() {
        return drive[0];
    }

    /** Output strafe power, after limiting. */
    public double strafe() {
        return drive[1];
    }

    /** Output turn power, after limiting. */
    public double turn() {
        return rot[0];
    }

    /**
     * Top-speed multiplier for slow mode, 0..1 (1 = full speed). Applied after stick shaping and
     * before limiting, so switching it on or off ramps smoothly.
     */
    public void setSpeedScale(double scale) {
        setSpeedScale(scale, scale);
    }

    /** Separate slow-mode multipliers for translation and turning, each 0..1. */
    public void setSpeedScale(double translate, double turn) {
        translateSpeedScale = clamp(translate, 0.0, 1.0);
        turnSpeedScale = clamp(turn, 0.0, 1.0);
    }

    /**
     * Acceleration multiplier for translation (speeding up AND slowing down). 1 = normal,
     * 0.5 = half the acceleration, so ramps take twice as long. Lower it while a lift/arm is up or
     * the robot is otherwise top-heavy. Turning is not affected (spinning rarely tips a robot).
     */
    public void setAccelScale(double scale) {
        accelScale = clamp(scale, 0.05, 4.0);
    }

    /** True while the output is still catching up to the (shaped, scaled) sticks. */
    public boolean isLimiting() {
        return Math.abs(drive[0] - driveTarget[0]) > 1e-6
                || Math.abs(drive[1] - driveTarget[1]) > 1e-6
                || Math.abs(rot[0] - rotTarget[0]) > 1e-6;
    }

    /** Output back to zero. Call at the start of TeleOp and when the driver gets control back. */
    public void reset() {
        reset(0.0, 0.0, 0.0);
    }

    /** Start from a known command (e.g. the one the robot is already running) instead of zero. */
    public void reset(double forward, double strafe, double turn) {
        drive[0] = driveTarget[0] = forward;
        drive[1] = driveTarget[1] = strafe;
        rot[0] = rotTarget[0] = turn;
        hasLastTime = false;   // first loop after a reset doesn't count the time spent away
    }

    /** Values for telemetry while tuning: target (what the sticks ask for) vs output (what's sent). */
    public Map<String, Object> debug() {
        Map<String, Object> map = new LinkedHashMap<>();
        map.put("slew.enabled", ENABLED);
        map.put("slew.limiting", isLimiting());
        map.put("slew.target.fwd", driveTarget[0]);
        map.put("slew.target.strafe", driveTarget[1]);
        map.put("slew.target.turn", rotTarget[0]);
        map.put("slew.out.fwd", drive[0]);
        map.put("slew.out.strafe", drive[1]);
        map.put("slew.out.turn", rot[0]);
        map.put("slew.speedScale", translateSpeedScale);
        map.put("slew.accelScale", accelScale);
        return map;
    }

    // ── Core ─────────────────────────────────────────────────────────────────

    /*
     * Moves cur toward target along a straight line, as far as this loop's time allows.
     * Works for any number of axes (2 for translation, 1 for turn).
     *
     * Speed along the line from cur to target is |cur + k*(target - cur)|. It can only fall then
     * rise (never the other way), so there are at most two phases:
     *   1. slowing: while cur . (target - cur) < 0, at the DECEL rate, up to the point where speed
     *      stops falling (zero for a straight reversal, or the target itself for a plain slow-down)
     *   2. speeding up: the rest of the way at the ACCEL rate, with whatever time is left this loop
     */
    private static void step(double[] cur, double[] target, double accelTime, double decelTime, double dt) {
        double timeLeft = dt;

        for (int phase = 0; phase < 2; phase++) {
            double distSq = 0.0, dot = 0.0;
            for (int i = 0; i < cur.length; i++) {
                double d = target[i] - cur[i];
                distSq += d * d;
                dot += cur[i] * d;
            }
            if (distSq < EPS * EPS) {          // already there
                System.arraycopy(target, 0, cur, 0, cur.length);
                return;
            }
            double dist = Math.sqrt(distSq);

            boolean slowing = dot < -EPS;
            // Length of this phase along the line: up to the slowest point, or the whole way.
            double phaseLength = slowing ? Math.min(dist, -dot / dist) : dist;

            double secondsPerUnit = slowing ? decelTime : accelTime;   // time to change by 1.0
            double maxMove = secondsPerUnit > 0 ? timeLeft / secondsPerUnit : Double.POSITIVE_INFINITY;
            double move = Math.min(phaseLength, maxMove);

            double k = move / dist;
            for (int i = 0; i < cur.length; i++) {
                cur[i] += (target[i] - cur[i]) * k;
            }

            if (move < phaseLength) return;    // out of time for this loop
            if (secondsPerUnit > 0) timeLeft -= move * secondsPerUnit;
            if (!slowing) {                    // speeding-up phase finished = reached target
                System.arraycopy(target, 0, cur, 0, cur.length);
                return;
            }
            // else: slowing phase done, loop again for the speeding-up phase
        }
    }

    /** Deadband, rescale to 0..1, then curve. Keeps the sign. */
    private static double shape(double value, double deadband, double exponent) {
        double a = Math.abs(value);
        if (a <= deadband) return 0.0;
        double x = Math.min(1.0, (a - deadband) / (1.0 - deadband));
        return Math.copySign(Math.pow(x, Math.max(0.2, exponent)), value);
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}