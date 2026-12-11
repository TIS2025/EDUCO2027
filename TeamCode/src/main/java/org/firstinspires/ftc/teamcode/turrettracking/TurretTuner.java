package org.firstinspires.ftc.teamcode.turrettracking;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import java.util.List;

/*
 * Turret Tuner - sets up every value in TurretConfig. Gamepad 1 only. The robot does NOT drive here:
 * push it by hand (or drive with your own TeleOp first). Change values live in Dashboard -> TurretConfig,
 * then copy them into TurretConfig.java.
 *
 *   INIT:  LB = RED, RB = BLUE.  START with the robot on the start spot (pose = start pose).
 *
 *   Y              tracking ON / OFF
 *   R-STICK CLICK  reset: pose = start pose, turret to center (robot on the start spot)
 *
 *   Tracking OFF (servo calibration):
 *     DPAD L / R   CENTER_POS -/+ 0.005        (until the shooter points straight along FACING_DEG)
 *     X / B        step the turret -1 / +1 deg (protractor check, finding the hard stops)
 *     A            turret back to 0 deg
 *
 *   Tracking ON:
 *     X / B        this alliance's calibration -/+ CALIB_STEP_DEG
 *     A            swap NEAR / FAR cell
 *     L-STICK CLICK  test target ON/OFF: a point TEST_TARGET_DIST straight out of the shooter
 *                    (turret at 0). Put an object there, turn / push the robot - turret must stay on it.
 */
@Config
@TeleOp(name = "Turret Tuner", group = "Turret")
public class TurretTuner extends CommandOpMode {

    public static double TEST_TARGET_DIST = 50;
    public static double CALIB_STEP_DEG = 0.5;

    private TurretTracker turret;
    private List<LynxModule> hubs;
    private final Gamepad cur = new Gamepad(), prev = new Gamepad();
    private double manualDeg = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        turret = new TurretTracker(hardwareMap, TurretSetup.createPoseSource(hardwareMap));
        turret.setEnabled(false);

        while (opModeInInit()) {
            if (gamepad1.left_bumper) TurretTracker.alliance = TurretTracker.Alliance.RED;
            if (gamepad1.right_bumper) TurretTracker.alliance = TurretTracker.Alliance.BLUE;
            telemetry.addData("Alliance (LB red / RB blue)", TurretTracker.alliance);
            telemetry.addLine("Robot on the START SPOT, then press START.");
            telemetry.update();
        }
        turret.resetToStart();
    }

    @Override
    public void run() {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        super.run(); // turret.periodic(): pose update + tracking

        prev.copy(cur);
        cur.copy(gamepad1);

        if (pressed(cur.y, prev.y)) turret.setEnabled(!turret.isEnabled());
        if (pressed(cur.right_stick_button, prev.right_stick_button)) {
            turret.resetToStart();
            manualDeg = 0;
            gamepad1.rumble(300);
        }

        if (turret.isEnabled()) {
            if (pressed(cur.x, prev.x)) TurretConfig.addCalibrationDeg(TurretTracker.alliance, -CALIB_STEP_DEG);
            if (pressed(cur.b, prev.b)) TurretConfig.addCalibrationDeg(TurretTracker.alliance, CALIB_STEP_DEG);
            if (pressed(cur.a, prev.a)) turret.swapCell();
            if (pressed(cur.left_stick_button, prev.left_stick_button)) {
                turret.setTestTarget(turret.hasTestTarget() ? null : testTargetAhead());
            }
        } else {
            if (pressed(cur.dpad_left, prev.dpad_left)) TurretConfig.CENTER_POS -= 0.005;
            if (pressed(cur.dpad_right, prev.dpad_right)) TurretConfig.CENTER_POS += 0.005;
            if (pressed(cur.x, prev.x)) manualDeg -= 1;
            if (pressed(cur.b, prev.b)) manualDeg += 1;
            if (pressed(cur.a, prev.a)) manualDeg = 0;
            manualDeg = Math.max(TurretConfig.MIN_DEG - TurretConfig.MANUAL_OVERTRAVEL_DEG,
                    Math.min(TurretConfig.MAX_DEG + TurretConfig.MANUAL_OVERTRAVEL_DEG, manualDeg));
            turret.getServos().setAngleDegUnclamped(manualDeg);
        }

        telemetry.addData("Tracking (Y)", turret.isEnabled() ? "ON  (X/B calib, A swap cell, L-stick test target)"
                : "OFF (dpad center, X/B step, A zero)");
        turret.addTelemetry(telemetry);
        double cmd = turret.getServos().getCommandDeg();
        telemetry.addData("Servo pos", "%.3f", TurretServos.servoPos(cmd));
        telemetry.addLine("--- TurretConfig ---");
        telemetry.addData("CENTER_POS / RANGE_DEG / DIR", "%.3f / %.1f / %.0f",
                TurretConfig.CENTER_POS, TurretConfig.RANGE_DEG, TurretConfig.DIR);
        telemetry.addData("MIN / MAX deg", "%.1f / %.1f  (servo %.3f / %.3f)", TurretConfig.MIN_DEG, TurretConfig.MAX_DEG,
                TurretServos.servoPos(TurretConfig.MIN_DEG), TurretServos.servoPos(TurretConfig.MAX_DEG));
        telemetry.addData("FACING / PIVOT", "%.0f deg / x %.1f y %.1f",
                TurretConfig.FACING_DEG, TurretConfig.PIVOT_X, TurretConfig.PIVOT_Y);
        telemetry.update();
    }

    /** Field point TEST_TARGET_DIST straight out of the shooter with the turret at 0. */
    private double[] testTargetAhead() {
        PoseSource p = turret.getPose();
        double[] pivot = TurretAimMath.pivot(p.x(), p.y(), p.heading());
        double dir = p.heading() + Math.toRadians(TurretConfig.FACING_DEG);
        return new double[]{pivot[0] + TEST_TARGET_DIST * Math.cos(dir), pivot[1] + TEST_TARGET_DIST * Math.sin(dir)};
    }

    private static boolean pressed(boolean now, boolean before) { return now && !before; }
}
