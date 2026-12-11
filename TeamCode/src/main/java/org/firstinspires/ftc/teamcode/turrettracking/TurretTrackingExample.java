package org.firstinspires.ftc.teamcode.turrettracking;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

/*
 * Minimal TeleOp with turret tracking - copy the marked lines into YOUR TeleOp.
 *
 *   INIT: LB = RED, RB = BLUE.
 *   R-STICK CLICK  reset (robot on the start spot)
 *   A              swap NEAR / FAR cell (after the hive tips)
 *   Y              tracking on / off
 */
@TeleOp(name = "Turret Tracking Example", group = "Turret")
public class TurretTrackingExample extends CommandOpMode {

    private TurretTracker turret;                                                     // <-- 1. field
    private final Gamepad cur = new Gamepad(), prev = new Gamepad();

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        // ... your drive / other subsystems here ...

        // <-- 2. create it (registers itself; tracks every loop in super.run()).
        //        In your TeleOp you can pass your own localizer / follower instead:
        //        new TurretTracker(hardwareMap, PoseSource.fromFollower(follower))
        turret = new TurretTracker(hardwareMap, TurretSetup.createPoseSource(hardwareMap));

        // <-- 3. start pose: Auto's last pose if an Auto ran, else the start spot.
        boolean fromAuto = turret.useAutoPose();
        while (opModeInInit()) {
            if (gamepad1.left_bumper) TurretTracker.alliance = TurretTracker.Alliance.RED;
            if (gamepad1.right_bumper) TurretTracker.alliance = TurretTracker.Alliance.BLUE;
            telemetry.addData("Alliance (LB red / RB blue)", TurretTracker.alliance);
            telemetry.addData("Pose", fromAuto ? "from Auto" : "start spot");
            telemetry.update();
        }
        if (!fromAuto) turret.resetToStart();
    }

    @Override
    public void run() {
        super.run(); // runs turret.periodic() - tracking happens here

        prev.copy(cur);
        cur.copy(gamepad1);

        // ... your drive code here ...

        // <-- 4. driver buttons
        if (cur.right_stick_button && !prev.right_stick_button) turret.resetToStart();
        if (cur.a && !prev.a) turret.swapCell();
        if (cur.y && !prev.y) turret.setEnabled(!turret.isEnabled());

        // <-- 5. telemetry (optional). turret.canShoot() = on target and in reach.
        turret.addTelemetry(telemetry);
        telemetry.addData("Can shoot", turret.canShoot());
        telemetry.update();
    }
}
