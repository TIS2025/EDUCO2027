package org.firstinspires.ftc.teamcode.turrettracking;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Turret tracking as one FTCLib subsystem. Create it in initialize() - it registers itself and tracks
 * every loop in periodic() (CommandOpMode's super.run()). See TurretTrackingExample.
 *
 *   turret = new TurretTracker(hardwareMap, PoseSource.fromLocalizer(localizer));
 *   turret.resetToStart();   // robot on the start spot
 *   turret.swapCell();       // hive tipped
 */
public class TurretTracker extends SubsystemBase {

    public enum Alliance { RED, BLUE }

    /** Which of the alliance's two cells faces up. */
    public enum Cell {
        NEAR, FAR;

        public Cell other() { return this == NEAR ? FAR : NEAR; }
    }

    /** Statics survive from Auto into TeleOp (same app run). */
    public static Alliance alliance = Alliance.RED;
    public static Cell upCell = Cell.NEAR;
    /** Driver trim (deg, + = turret turns left) on top of TurretConfig calibration. TeleOp buttons change it. */
    public static double trimDeg = 0;
    /** Pose saved by Auto (savePoseForTeleOp). TeleOp uses it once (useAutoPose) and clears it. */
    private static double[] autoEndPose = null;

    private final PoseSource pose;
    private final TurretServos servos;
    private boolean enabled = true;
    private double[] testTarget = null;
    private double aimRad, dx, dy;

    public TurretTracker(HardwareMap hardwareMap, PoseSource pose) {
        this.pose = pose;
        this.servos = new TurretServos(hardwareMap);
        servos.reset();
    }

    @Override
    public void periodic() {
        pose.update();
        double[] t = getTarget();
        double[] p = TurretAimMath.pivot(pose.x(), pose.y(), pose.heading());
        dx = t[0] - p[0];
        dy = t[1] - p[1];
        aimRad = TurretAimMath.aimRad(pose.x(), pose.y(), pose.heading(),
                pose.vx(), pose.vy(), pose.omega(), t[0], t[1], TurretConfig.calibrationDeg(alliance) + trimDeg);
        if (enabled) servos.track(aimRad);
    }

    // ---------------- driver actions ----------------

    /** Robot sits on the alliance start spot: pose = start pose, turret back to center. */
    public void resetToStart() {
        double[] s = TurretConfig.startPose(alliance);
        pose.setPose(s[0], s[1], s[2]);
        servos.reset();
    }

    /** Use Auto's final pose if an Auto ran (call once in TeleOp init). Returns false if there was none. */
    public boolean useAutoPose() {
        if (autoEndPose == null) return false;
        pose.setPose(autoEndPose[0], autoEndPose[1], autoEndPose[2]);
        autoEndPose = null;
        return true;
    }

    /** Call from Auto (every loop or at the end) so TeleOp starts from Auto's final pose. */
    public void savePoseForTeleOp() {
        autoEndPose = new double[]{pose.x(), pose.y(), pose.heading()};
    }

    public void swapCell() { upCell = upCell.other(); }

    public void setEnabled(boolean on) { enabled = on; }
    public boolean isEnabled() { return enabled; }

    /** Aim at an arbitrary field point instead of the cell (Turret Tuner test target). null = back to the cell. */
    public void setTestTarget(double[] xy) { testTarget = xy; }
    public boolean hasTestTarget() { return testTarget != null; }

    // ---------------- readouts ----------------

    public double[] getTarget() { return testTarget != null ? testTarget : TurretConfig.target(alliance, upCell); }
    public double getAimRad() { return aimRad; }
    public double getAimDeg() { return Math.toDegrees(aimRad); }
    public double getDx() { return dx; }
    public double getDy() { return dy; }
    public double getDistance() { return Math.hypot(dx, dy); }
    public String getStatus() { return enabled ? servos.status(aimRad) : "OFF"; }

    /** Tracking and the target is inside the turret's reach. */
    public boolean canShoot() { return enabled && !servos.isCentered() && !TurretServos.outOfRange(aimRad); }

    public TurretServos getServos() { return servos; }
    public PoseSource getPose() { return pose; }

    public void addTelemetry(Telemetry telemetry) {
        double[] t = getTarget();
        telemetry.addData("Turret", "%s | %s %s cell", getStatus(), alliance, upCell);
        telemetry.addData("Target", testTarget != null ? "TEST x %.1f y %.1f" : "x %.1f y %.1f", t[0], t[1]);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f deg", pose.x(), pose.y(),
                Math.toDegrees(TurretAimMath.normalize(pose.heading())));
        telemetry.addData("|dx| / |dy| / dist", "%.1f / %.1f / %.1f in", Math.abs(dx), Math.abs(dy), getDistance());
        telemetry.addData("Aim wants / cmd (deg)", "%.1f / %.1f", getAimDeg(), servos.getCommandDeg());
        telemetry.addData("Calibration " + alliance + " / trim", "%.1f / %.1f deg", TurretConfig.calibrationDeg(alliance), trimDeg);
    }
}
