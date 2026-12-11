package org.firstinspires.ftc.teamcode.turrettracking;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/**
 * Turret hardware: one or two position servos turning the turret together (no encoder).
 * Angle in degrees: 0 = shooter along TurretConfig.FACING_DEG, + = CCW. All numbers from TurretConfig.
 */
public class TurretServos {

    private final Servo left;
    private final Servo right; // null = single servo
    private double commandDeg = 0;
    private boolean centered = false;

    public TurretServos(HardwareMap hardwareMap) {
        left = hardwareMap.get(Servo.class, TurretConfig.LEFT_SERVO);
        right = TurretConfig.RIGHT_SERVO == null || TurretConfig.RIGHT_SERVO.isEmpty()
                ? null : hardwareMap.get(Servo.class, TurretConfig.RIGHT_SERVO);
    }

    /** Turret angle (deg) -> servo position (0..1). */
    public static double servoPos(double deg) {
        return Range.clip(TurretConfig.CENTER_POS + TurretConfig.DIR * deg / TurretConfig.RANGE_DEG, 0, 1);
    }

    /** Turret to deg, clamped to MIN_DEG..MAX_DEG. */
    public void setAngleDeg(double deg) {
        setAngleDegUnclamped(Range.clip(deg, TurretConfig.MIN_DEG, TurretConfig.MAX_DEG));
    }

    /** No soft-limit clamp - Turret Tuner only (finding the hard stops). Keep away from the stops. */
    public void setAngleDegUnclamped(double deg) {
        commandDeg = deg;
        double pos = servoPos(deg);
        left.setPosition(pos);
        if (right != null) right.setPosition(TurretConfig.RIGHT_INVERTED ? 1 - pos : pos);
    }

    /**
     * Tracking: aim at rad. Inside the limits -> go there. A bit past a limit -> park at that limit (the
     * driver turns the robot a little). Far past (target behind) -> center, with hysteresis so a target on
     * the boundary can't flip the turret between limit and center every loop.
     */
    public void track(double rad) {
        double deg = Math.toDegrees(rad);
        double over = Math.max(TurretConfig.MIN_DEG - deg, deg - TurretConfig.MAX_DEG);
        if (centered) {
            if (over < TurretConfig.PARK_MARGIN_DEG - TurretConfig.PARK_HYSTERESIS_DEG) centered = false;
        } else if (over > TurretConfig.PARK_MARGIN_DEG) {
            centered = true;
        }
        setAngleDeg(centered ? 0 : deg);
    }

    /** Turret to center and forget the out-of-reach state. */
    public void reset() {
        centered = false;
        setAngleDeg(0);
    }

    /** True if the requested angle is past the limits (turret pinned - don't shoot). */
    public static boolean outOfRange(double rad) {
        double deg = Math.toDegrees(rad);
        return deg < TurretConfig.MIN_DEG || deg > TurretConfig.MAX_DEG;
    }

    /** What track(rad) is doing, for telemetry. */
    public String status(double rad) {
        if (centered) return "OUT OF REACH - centered (turn the robot toward the target)";
        if (outOfRange(rad)) return "AT LIMIT - turn the robot a little";
        return "TRACKING";
    }

    public boolean isCentered() { return centered; }
    public double getCommandDeg() { return commandDeg; }
}
