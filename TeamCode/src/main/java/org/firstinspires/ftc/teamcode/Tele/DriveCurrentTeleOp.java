package org.firstinspires.ftc.teamcode.Tele;

import com.pedropathing.follower.Follower;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.List;

/**
 * Pedro Pathing 3.x (com.pedropathing:revhub:3.0.x) TeleOp that drives with the Follower
 * and prints drivetrain current on the Driver Station.
 *
 * Controls: left stick = drive/strafe, right stick X = turn, A = reset peak readings.
 *
 * On Pedro 2.x, see the notes at the bottom of this file.
 */
@TeleOp(name = "Drive Current Telemetry", group = "Test")
public class DriveCurrentTeleOp extends OpMode {
    private Follower follower;
    private Mecanum mecanum;
    private DriveCurrentMonitor driveCurrent;
    private List<LynxModule> hubs;

    @Override
    public void init() {
        // Bulk reads keep encoder / alert reads cheap. Current reads are still separate.
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        follower = Constants.create(hardwareMap);   // your v3 Constants factory
        mecanum = (Mecanum) follower.drivetrain;      // v3: public final field

        // Use the same names Pedro was configured with, so they never drift apart.
        driveCurrent = DriveCurrentMonitor.fromNames(hardwareMap, 100,
                mecanum.config.frontLeftName.get(),
                mecanum.config.backLeftName.get(),
                mecanum.config.frontRightName.get(),
                mecanum.config.backRightName.get());
        driveCurrent.setAlert(8.0);                    // amps; tune for your motors

        telemetry.addLine("Ready");
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        // v3 manual drive is robot-centric: (forward, strafe-left, turn-CCW)
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();



        if (gamepad1.a) driveCurrent.resetPeaks();

        driveCurrent.update();
        driveCurrent.addTelemetry(telemetry);
        telemetry.addData("Any motor over alert", driveCurrent.anyOverCurrent());

        // Hub-level total (everything on that hub, not just drive). One extra read per hub.
        for (LynxModule hub : hubs) {
            telemetry.addData("Hub " + hub.getModuleAddress() + " total (A)", "%.2f",
                    hub.getCurrent(CurrentUnit.AMPS));
        }

        telemetry.update();
    }

    @Override
    public void stop() {
        follower.stop();
    }
}

/*
 * ---------------- Pedro Pathing 2.x (com.pedropathing:ftc:2.x) ----------------
 * Replace the follower/mecanum lines in init() with:
 *
 *   import com.pedropathing.ftc.drivetrains.Mecanum;
 *
 *   follower = Constants.createFollower(hardwareMap);
 *   follower.startTeleopDrive();
 *   Mecanum mecanum = (Mecanum) follower.getDrivetrain();
 *   // getMotors() order is: leftFront, leftRear, rightFront, rightRear
 *   driveCurrent = new DriveCurrentMonitor(mecanum.getMotors(),
 *           new String[]{"LF", "LR", "RF", "RR"}, 100);
 *
 * and in loop() replace follower.manual(...) with:
 *
 *   follower.setTeleOpDrive(-gamepad1.left_stick_y, -gamepad1.left_stick_x,
 *           -gamepad1.right_stick_x, true);
 *
 * and drop the stop() override (v2 Follower has no stop()).
 */