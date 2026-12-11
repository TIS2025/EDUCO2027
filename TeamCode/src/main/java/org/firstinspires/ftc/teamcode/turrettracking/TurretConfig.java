package org.firstinspires.ftc.teamcode.turrettracking;

import com.acmerobotics.dashboard.config.Config;

/**
 * EVERY robot-specific number for turret tracking lives here. This (plus TurretSetup) is the only file
 * you edit for a new robot. @Config = live-editable in FTC Dashboard (192.168.43.1:8080/dash) - tune
 * there with the Turret Tuner OpMode, then copy the final values back into this file.
 *
 * MEASURE, DON'T GUESS. Defaults are SB BioBuzz's robot-tested values - they are WRONG for any other robot.
 * Follow README.md for the order to measure / tune them.
 *
 * Frames: x, y in inches, heading in degrees CCW+ (0 = +x, 90 = +y).
 * Robot frame: +x = robot FRONT, +y = robot LEFT. Turret angle 0 = shooter pointing FACING_DEG, + = CCW.
 */
@Config
public class TurretConfig {

    //TODO ---------------- 1. SERVO NAMES (Driver Hub robot configuration) ----------------
    public static String LEFT_SERVO = "turret1";
    /** Second servo on the same turret. "" = only one servo. */
    public static String RIGHT_SERVO = "turret2";
    /** true if the second servo is mounted mirrored (needs 1 - pos to turn the same way). */
    public static boolean RIGHT_INVERTED = false;

    //TODO ---------------- 2. SERVO CALIBRATION (Turret Tuner, tracking OFF) ----------------
    /** Servo position with the shooter pointing straight along FACING_DEG. Tuner: dpad L/R. */
    public static double CENTER_POS = 0.53;  // EDUCO: tuned in Turret Tuner (shooter straight out the front)
    /**
     * Turret degrees for the FULL 0..1 servo range.
     * Measure: find both hard stops (servo positions where it buzzes), protractor the angle between them:
     *   RANGE_DEG = degrees between stops / (stopPosHigh - stopPosLow).
     * SB BioBuzz: 180 deg between 0.133 and 0.847 -> 180 / 0.714 = 252.
     */
    public static double RANGE_DEG = 280;   // EDUCO: 200 deg (100 + 100, protractor) between servo 0.158 and 0.872 -> 200 / 0.714
    /** +1 if a higher servo position turns the turret CCW (left, seen from above), -1 if CW. */
    public static double DIR = 1;
    /** Soft limits (deg) - 3+ deg INSIDE the hard stops so the servos never stall (they get hot). */
    public static double MIN_DEG = -90;   // EDUCO: real degrees with RANGE_DEG 280 (servo ~0.194)
    public static double MAX_DEG = 90;    // EDUCO: real degrees with RANGE_DEG 280 (servo ~0.836)

    //TODO ---------------- 3. TURRET MOUNTING (tape measure / CAD) ----------------
    /** Where the shooter points at turret 0, relative to the robot FRONT: 0 = out the front, 180 = out the back. */
    public static double FACING_DEG = 0;   // EDUCO: shooter points out the FRONT at CENTER_POS (checked in Tuner)
    /** Turret rotation axis relative to the robot CENTER (the odometry point): +x forward, +y left (in). */
    public static double PIVOT_X = 1.29;   // EDUCO: measured
    public static double PIVOT_Y = 0;

    //TODO ---------------- 4. FIELD: START POSES (what the reset button sets) ----------------
    // Robot CENTER on the alliance start spot, same map as the cell points (Pedro field map).
    // EDUCO field map (same as their Pedro Autos). Reset spots chosen by the team:
    // red = field corner (0, 0), blue = field corner (144, 0), both heading 0.
    public static double RED_START_X = 6.644, RED_START_Y = 8.969, RED_START_H_DEG = 0;
    public static double BLUE_START_X = 137.356, BLUE_START_Y = 135.031, BLUE_START_H_DEG = 0;

    //TODO ---------------- 5. FIELD: AIM POINTS (where the turret aims per cell, same frame as the start poses) ----------------
    // NEAR = goal 1 (low y, nearer the start), FAR = goal 2. A button swaps.
    public static double RED_NEAR_X = 57.35, RED_NEAR_Y = 52.67;
    public static double RED_FAR_X = 57.35, RED_FAR_Y = 88.61;
    public static double BLUE_NEAR_X = 86.65, BLUE_NEAR_Y = 52.67;
    public static double BLUE_FAR_X = 86.65, BLUE_FAR_Y = 88.61;

    //TODO ---------------- 6. AIM CALIBRATION (Turret Tuner, tracking ON, X / B) ----------------
    /** Constant offset (deg) per alliance if the turret is ALWAYS a bit left/right of the target.
     *  If it's right at one spot and off at another, the aim point or RANGE_DEG is wrong instead. */
    public static double RED_CALIBRATION_DEG = 0;
    public static double BLUE_CALIBRATION_DEG = 0;

    //TODO ---------------- 7. LEAD (only for shooting while moving - leave 0 otherwise) ----------------
    /** Seconds of lead against robot spin. Raise in 0.01 steps only if the turret TRAILS while spinning. */
    public static double ANGULAR_K = 0;
    /** Seconds of lead while strafing past the target. Raise in 0.01 steps only if it TRAILS while driving. */
    public static double TRANSLATION_LEAD_TIME = 0;
    /** Velocity filter for the lead terms: 1 = raw, smaller = smoother but laggier. */
    public static double VEL_ALPHA = 0.3;

    //TODO ---------------- 8. OUT-OF-REACH BEHAVIOR ----------------
    /** Target up to this far past a limit -> park at the limit; further -> go to center. */
    public static double PARK_MARGIN_DEG = 30;
    /** Target must come this far back inside the margin before the turret leaves center. */
    public static double PARK_HYSTERESIS_DEG = 5;
    /** Turret Tuner manual stepping may go this far past MIN/MAX (to find the hard stops). */
    public static double MANUAL_OVERTRAVEL_DEG = 3;

    // ---------------- helpers (no need to edit) ----------------

    /** {x, y} of the aim point for an alliance + up cell. */
    public static double[] target(TurretTracker.Alliance alliance, TurretTracker.Cell cell) {
        if (alliance == TurretTracker.Alliance.RED) {
            return cell == TurretTracker.Cell.NEAR
                    ? new double[]{RED_NEAR_X, RED_NEAR_Y} : new double[]{RED_FAR_X, RED_FAR_Y};
        }
        return cell == TurretTracker.Cell.NEAR
                ? new double[]{BLUE_NEAR_X, BLUE_NEAR_Y} : new double[]{BLUE_FAR_X, BLUE_FAR_Y};
    }

    /** {x, y, headingRad} of the alliance start pose. */
    public static double[] startPose(TurretTracker.Alliance alliance) {
        return alliance == TurretTracker.Alliance.RED
                ? new double[]{RED_START_X, RED_START_Y, Math.toRadians(RED_START_H_DEG)}
                : new double[]{BLUE_START_X, BLUE_START_Y, Math.toRadians(BLUE_START_H_DEG)};
    }

    public static double calibrationDeg(TurretTracker.Alliance alliance) {
        return alliance == TurretTracker.Alliance.RED ? RED_CALIBRATION_DEG : BLUE_CALIBRATION_DEG;
    }

    public static void addCalibrationDeg(TurretTracker.Alliance alliance, double deg) {
        if (alliance == TurretTracker.Alliance.RED) RED_CALIBRATION_DEG += deg;
        else BLUE_CALIBRATION_DEG += deg;
    }
}
