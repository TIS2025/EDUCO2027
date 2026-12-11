package org.firstinspires.ftc.teamcode.turrettracking;

/**
 * Pure turret math (no hardware). Ported from REVAMPED's SimpleShooterMath turret part, plus the turret
 * pivot offset and the shooter facing direction.
 *
 *   turret angle = atan2(target - pivot) - heading - FACING_DEG + calibration
 *                  - omega * ANGULAR_K                         (robot spinning under the turret)
 *                  + d(bearing)/dt * TRANSLATION_LEAD_TIME     (target sweeping past while strafing)
 */
public final class TurretAimMath {
    private TurretAimMath() {}

    /** Field {x, y} of the turret pivot for a robot pose (in, rad). */
    public static double[] pivot(double x, double y, double heading) {
        double cos = Math.cos(heading), sin = Math.sin(heading);
        return new double[]{
                x + cos * TurretConfig.PIVOT_X - sin * TurretConfig.PIVOT_Y,
                y + sin * TurretConfig.PIVOT_X + cos * TurretConfig.PIVOT_Y};
    }

    /**
     * Turret angle (rad, -pi..pi) that points the shooter at (tx, ty).
     * @param vx,vy  field velocity (in/s), omega angular velocity (rad/s, CCW+) - only used by the lead terms.
     */
    public static double aimRad(double x, double y, double heading, double vx, double vy, double omega,
                                double tx, double ty, double calibrationDeg) {
        double[] p = pivot(x, y, heading);
        double dx = tx - p[0], dy = ty - p[1];
        double angle = Math.atan2(dy, dx) - heading
                - Math.toRadians(TurretConfig.FACING_DEG)
                + Math.toRadians(calibrationDeg);
        angle -= omega * TurretConfig.ANGULAR_K;
        double r2 = dx * dx + dy * dy;
        if (r2 > 1) angle += (dy * vx - dx * vy) / r2 * TurretConfig.TRANSLATION_LEAD_TIME;
        return normalize(angle);
    }

    /** Wrap to -pi..pi. */
    public static double normalize(double rad) {
        while (rad >= Math.PI) rad -= 2 * Math.PI;
        while (rad < -Math.PI) rad += 2 * Math.PI;
        return rad;
    }
}
