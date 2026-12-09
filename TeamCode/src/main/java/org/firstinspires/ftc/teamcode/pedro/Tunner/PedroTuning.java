package org.firstinspires.ftc.teamcode.pedro.Tunner;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Pedro Line Tuning", group = "Tuning")
public class PedroTuning extends LinearOpMode {

    private Follower follower;
    private final Pose start = new Pose(0, 0, 0);

    private boolean goingOut = true;
    private boolean lastA;

    // current leg
    private double legTargetX = 0;
    private double legDir = 1;
    private double maxLateral = 0;      // biggest sideways drift (in)
    private double maxHeading = 0;      // biggest heading error (deg)
    private double minRemaining = 1e9;  // negative = overshoot (in)

    // result of the last finished leg
    private double endForward = 0, endLateral = 0, endHeading = 0;
    private double resMaxLateral = 0, resMaxHeading = 0, resOvershoot = 0;
    private int legCount = 0;

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);
        follower.setPose(start);            // verify name in 3.0.2

        telemetry.addLine("A = apply new Tunables (rebuild follower)");
        telemetry.update();

        waitForStart();
        sendNext();

        while (opModeIsActive()) {

            if (gamepad1.a && !lastA) {
                follower = Constants.create(hardwareMap);
                follower.setPose(start);
                goingOut = true;
                sendNext();
            }
            lastA = gamepad1.a;

            Pose p = follower.pose();
            double headingDeg = Math.toDegrees(p.heading());

            // track errors during the leg
            maxLateral = Math.max(maxLateral, Math.abs(p.y()));
            maxHeading = Math.max(maxHeading, Math.abs(headingDeg));
            double remaining = (legTargetX - p.x()) * legDir;
            minRemaining = Math.min(minRemaining, remaining);

            // leg finished -> save results, start next leg
            if (!follower.isBusy()) {       // see isBusy note
                endForward = remaining;
                endLateral = p.y();
                endHeading = headingDeg;
                resMaxLateral = maxLateral;
                resMaxHeading = maxHeading;
                resOvershoot = Math.max(0, -minRemaining);
                legCount++;
                sendNext();
            }

            follower.update();

            telemetry.addLine("=== LAST LEG RESULT ===");
            telemetry.addData("legs done", legCount);
            telemetry.addData("FORWARD end error (+short / -over) in", endForward);
            telemetry.addData("FORWARD max overshoot in", resOvershoot);
            telemetry.addData("LATERAL end error in", endLateral);
            telemetry.addData("LATERAL max drift in", resMaxLateral);
            telemetry.addData("HEADING end error deg", endHeading);
            telemetry.addData("HEADING max error deg", resMaxHeading);
            telemetry.addLine("=== LIVE ===");
            telemetry.addData("x", p.x());
            telemetry.addData("y", p.y());
            telemetry.addData("heading deg", headingDeg);
            telemetry.update();
        }
    }

    private void sendNext() {
        Pose far = new Pose(Tunables.distance, 0, 0);
        Pose from = goingOut ? start : far;
        Pose to   = goingOut ? far : start;

        legTargetX = to.x();
        legDir = goingOut ? 1 : -1;
        maxLateral = 0;
        maxHeading = 0;
        minRemaining = 1e9;

        follower.follow(Paths.line(from, to).constant(start)); // holds heading 0
        goingOut = !goingOut;
    }
}