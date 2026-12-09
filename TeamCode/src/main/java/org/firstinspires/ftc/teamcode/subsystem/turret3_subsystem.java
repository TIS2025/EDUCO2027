package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;

@Config
public class turret3_subsystem {

    public static double REST = 0.52;
    public static double FULL_ROTATION = 0.5;       // servo travel per 360 deg, positive = CCW
    public static double LEFT_LIMIT = 0.83;
    public static double RIGHT_LIMIT = 0.18;
    public static double INIT_POS = 0.52;

    public static double RED1_X = 57.35, RED1_Y = 52.67;
    public static double RED2_X = 57.35, RED2_Y = 88.61;
    public static double SWITCH_Y = 72, BLEND = 12;   // goal 1 -> goal 2 blended over BLEND inches of y

    public static double OFFSET_DEG = 0;              // calibration, + = turret turns left
    public static double WRITE_TOL = 0.001;

    public boolean red = true;
    public boolean tracking = true;
    public double nudgeDeg, relDeg, distance, goalT;

    private final RobotHardware robot;
    private double lastPos = Double.NaN;
    private double target = INIT_POS;

    public turret3_subsystem(RobotHardware robot) {
        this.robot = robot;
    }

    public void update(double x, double y, double h) {
        if (!tracking) return;

        goalT = BLEND > 0 ? Range.clip((y - SWITCH_Y) / BLEND + 0.5, 0, 1) : (y > SWITCH_Y ? 1 : 0);
        double gx = RED1_X + goalT * (RED2_X - RED1_X);
        double gy = RED1_Y + goalT * (RED2_Y - RED1_Y);
        if (!red) gx = 144 - gx;

        double dx = gx - x, dy = gy - y;
        distance = Math.hypot(dx, dy);

        double c = Math.PI * (LEFT_LIMIT + RIGHT_LIMIT - 2 * REST) / FULL_ROTATION;
        double d = Math.atan2(dy, dx) - h + Math.toRadians(OFFSET_DEG + nudgeDeg) - c;
        double rel = c + Math.atan2(Math.sin(d), Math.cos(d));
        relDeg = Math.toDegrees(rel);

        target = clip(REST + rel / (2 * Math.PI) * FULL_ROTATION);
        write(target);
    }

    public void setAlliance(boolean red) {
        this.red = red;
    }

    public void nudge(double deg) {
        nudgeDeg += deg;
    }

    public void resetNudge() {
        nudgeDeg = 0;
    }

    public void setTracking(boolean on) {
        tracking = on;
        lastPos = Double.NaN;
        if (!on) setPosition(INIT_POS);
    }

    public void toggle() {
        setTracking(!tracking);
    }

    public void setPosition(double pos) {
        target = clip(pos);
        write(target);
    }

    public double getTarget() {
        return target;
    }

    private static double clip(double pos) {
        return Range.clip(pos, Math.min(LEFT_LIMIT, RIGHT_LIMIT), Math.max(LEFT_LIMIT, RIGHT_LIMIT));
    }

    private void write(double pos) {
        if (!Double.isNaN(lastPos) && Math.abs(pos - lastPos) < WRITE_TOL) return;
        robot.turret1.setPosition(pos + 0.01);
        robot.turret2.setPosition(pos);
        lastPos = pos;
    }
}

/*
package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.hdware.hardware;

@Config
public class turret3_subsystem extends SubsystemBase {

    public static double REST = 0.52;             // servo position with turret facing robot-forward
    public static double FULL_ROTATION = 0.85;    // servo travel per 360 deg, positive = CCW
    public static double LEFT_LIMIT = 0.75;
    public static double RIGHT_LIMIT = 0.05;
    public static double INIT_POS = 0.5;

    // red goals in field inches, blue is mirrored about x = 72
    public static double RED1_X = 57.35, RED1_Y = 52.67;
    public static double RED2_X = 57.35, RED2_Y = 88.61;
    public static double SWITCH_Y = 72, SWITCH_HYST = 3;

    public static double OFFSET_STEP_DEG = 1;
    public static double VEL_TAU = 0.06;          // s, velocity filter time constant
    public static double MIN_SPEED = 4;           // in/s, below this shoot-on-the-move sees zero velocity
    public static double MIN_SOTM_DIST = 24;      // in, no shoot-on-the-move closer than this
    public static double MAX_RATE = 1.5;          // servo units/s slew limit
    public static double WRITE_TOL = 0.001;
    public static double K_TIME = 1.0;
    public static int ITERATIONS = 3;
    public static double[] DIST = {36, 72, 108, 144};
    public static double[] AIR = {0.45, 0.66, 0.90, 1.10};

    private static final double TWO_PI = 2 * Math.PI;
    private static final double MAX_SPEED_SQ = 150 * 150;

    public boolean red = true;
    public boolean tracking = true;
    public boolean sotm = true;
    public double offsetDeg;
    public double distance, relDeg;

    private final hardware robot;
    private boolean upper, hasPose;
    private double px, py, vx, vy;
    private double cmd = Double.NaN, lastPos = Double.NaN;
    private long lastNs;

    public turret3_subsystem(hardware robot) {
        this.robot = robot;
    }

    // x, y in inches, h in radians (field frame, from follower.pose())
    public void update(double x, double y, double h) {
        long now = System.nanoTime();
        double dt = (now - lastNs) * 1e-9;
        lastNs = now;

        if (hasPose && dt > 1e-4) {
            double rx = (x - px) / dt, ry = (y - py) / dt;
            if (rx * rx + ry * ry < MAX_SPEED_SQ) {
                double a = dt / (VEL_TAU + dt);
                vx += a * (rx - vx);
                vy += a * (ry - vy);
            } else {
                vx = 0;
                vy = 0;
            }
        }
        px = x;
        py = y;
        hasPose = true;

        if (!tracking) return;

        double target = solve(x, y, h);
        cmd = Double.isNaN(cmd) ? target : cmd + Range.clip(target - cmd, -MAX_RATE * dt, MAX_RATE * dt);
        write(cmd);
    }

    private double solve(double x, double y, double h) {
        if (!upper && y > SWITCH_Y + SWITCH_HYST) upper = true;
        else if (upper && y < SWITCH_Y - SWITCH_HYST) upper = false;

        double gx = upper ? RED2_X : RED1_X;
        double gy = upper ? RED2_Y : RED1_Y;
        if (!red) gx = 144 - gx;

        double ax = gx, ay = gy;
        double dx = gx - x, dy = gy - y;
        distance = Math.sqrt(dx * dx + dy * dy);

        if (sotm && distance > MIN_SOTM_DIST && vx * vx + vy * vy > MIN_SPEED * MIN_SPEED) {
            double t = airTime(distance);
            for (int i = 0; i < ITERATIONS; i++) {
                ax = gx - vx * t;
                ay = gy - vy * t;
                double ex = ax - x, ey = ay - y;
                t = airTime(Math.sqrt(ex * ex + ey * ey));
            }
            double ex = ax - x, ey = ay - y;
            distance = Math.sqrt(ex * ex + ey * ey);
        }

        double centre = ((LEFT_LIMIT + RIGHT_LIMIT) / 2 - REST) / FULL_ROTATION * TWO_PI;
        double rel = wrap(Math.atan2(ay - y, ax - x) - h + Math.toRadians(offsetDeg), centre);
        relDeg = Math.toDegrees(rel);
        return clip(REST + rel / TWO_PI * FULL_ROTATION);
    }

    private static double airTime(double dist) {
        int i = 0;
        while (i < DIST.length - 2 && dist >= DIST[i + 1]) i++;
        double t = Range.clip((dist - DIST[i]) / (DIST[i + 1] - DIST[i]), 0, 1);
        return K_TIME * (AIR[i] + t * (AIR[i + 1] - AIR[i]));
    }

    private static double wrap(double a, double centre) {
        while (a > centre + Math.PI) a -= TWO_PI;
        while (a <= centre - Math.PI) a += TWO_PI;
        return a;
    }

    private static double clip(double pos) {
        return Range.clip(pos, Math.min(LEFT_LIMIT, RIGHT_LIMIT), Math.max(LEFT_LIMIT, RIGHT_LIMIT));
    }

    private void write(double pos) {
        if (Math.abs(pos - lastPos) < WRITE_TOL) return;   // NaN lastPos always writes
        robot.turret1.setPosition(pos);
        robot.turret2.setPosition(pos);
        lastPos = pos;
    }

    public void setPosition(double pos) {
        cmd = clip(pos);
        write(cmd);
    }

    public void setTracking(boolean on) {
        tracking = on;
        if (!on) setPosition(INIT_POS);
    }

    public void setAlliance(boolean red) {
        this.red = red;
    }

    public void nudge(double steps) {
        offsetDeg += steps * OFFSET_STEP_DEG;
    }

    public void resetOffset() {
        offsetDeg = 0;
    }

    public String goalName() {
        return (red ? "RED" : "BLUE") + (upper ? "2" : "1");
    }

    public double getTarget() {
        return Double.isNaN(cmd) ? INIT_POS : cmd;
    }
}
 */