////package org.firstinspires.ftc.teamcode.pedro.Tunner;
////
////import com.bylazar.telemetry.PanelsTelemetry;
////import com.bylazar.telemetry.TelemetryManager;
////import com.pedropathing.follower.Follower;
////import com.pedropathing.math.Pose;
////import com.qualcomm.robotcore.eventloop.opmode.OpMode;
////import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
////import com.pedropathing.localization.*;
////
////import org.firstinspires.ftc.teamcode.pedro.Constants;
////
////@TeleOp(name = "Localization Panels", group = "Test")
////public class LocalizationPanels extends OpMode {
////
////    private Follower follower;
////    private TelemetryManager panelsTelemetry;
////
////    @Override
////    public void init() {
////        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
////
////        follower = Constants.create(hardwareMap);
////        follower.setPose(new Pose(72, 72, Math.toRadians(0)));
////
////        Drawing.init();
////    }
////
////    @Override
////    public void start() {
////        follower.manual();
////    }
////
////    @Override
////    public void loop() {
////        follower.manual(
////                -gamepad1.left_stick_y,   // forward
////                -gamepad1.left_stick_x,   // lateral
////                -gamepad1.right_stick_x   // turn
////        );
////        follower.update();
////
////        double x = follower.pose().x();
////        double y = follower.pose().y();
////        double h = follower.pose().heading();
////
////        Drawing.draw(x, y, h);
////
////        panelsTelemetry.debug("X (in)", x);
////        panelsTelemetry.debug("Y (in)", y);
////        panelsTelemetry.debug("Heading (deg)", Math.toDegrees(h));
////        panelsTelemetry.update(telemetry);
////    }
////}
//
//
//
//
//
//package org.firstinspires.ftc.teamcode.pedro.Tunner;
//
//import com.bylazar.telemetry.PanelsTelemetry;
//import com.bylazar.telemetry.TelemetryManager;
//import com.pedropathing.follower.Follower;
//import com.qualcomm.robotcore.eventloop.opmode.OpMode;
//import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//
//import org.firstinspires.ftc.teamcode.pedro.Constants;
//
//@TeleOp(name = "Localization Panels", group = "Test")
//public class LocalizationPanels extends OpMode {
//
//    private Follower follower;
//    private TelemetryManager panelsTelemetry;
//
//    @Override
//    public void init() {
//        panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
//        follower = Constants.create(hardwareMap);
//        Drawing.init();
//    }
//
//    @Override
//    public void loop() {
//        follower.manual(
//                -gamepad1.left_stick_y,   // forward
//                -gamepad1.left_stick_x,   // lateral
//                -gamepad1.right_stick_x   // turn
//        );
//        follower.update();
//
//        double x = follower.pose().x();
//        double y = follower.pose().y();
//        double h = follower.pose().heading();
//
////        Drawing.draw(x, y, h);
//
////        panelsTelemetry.debug("X (in)", x);
////        panelsTelemetry.debug("Y (in)", y);
////        panelsTelemetry.debug("Heading (deg)", Math.toDegrees(h));
////        panelsTelemetry.update(telemetry);
//        telemetry.addData()
//    }
//}