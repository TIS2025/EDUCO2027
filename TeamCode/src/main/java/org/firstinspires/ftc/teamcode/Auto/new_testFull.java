package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class new_testFull extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(60, 7, 180);
    private final Pose garden = poseFactory.of(12, 16, 270);
    private final Pose gardenControl1 = poseFactory.of(10.2092, 35.915, 0);
    private final Pose point2Start = poseFactory.of(12, 16, 270);
    private final Pose point2 = poseFactory.of(10, 7, 270);
    private final Pose shoot2Start = poseFactory.of(10, 7, 270);
    private final Pose shoot2 = poseFactory.of(57, 127, 180);
    private final Pose shoot2Control1 = poseFactory.of(23.2384, 40.5878, 0);
    private final Pose shoot2Control2 = poseFactory.of(18.266, 94.3725, 0);
    private final Pose flower1Start = poseFactory.of(57, 127, 180);
    private final Pose flower1 = poseFactory.of(47, 127, 90);
    private final Pose shoot3Start = poseFactory.of(47, 127, 90);
    private final Pose shoot3 = poseFactory.of(57, 127, 180);
    private final Pose flower2Start = poseFactory.of(57, 127, 270);
    private final Pose flower2 = poseFactory.of(16, 46, 180);
    private final Pose flower2Control1 = poseFactory.of(19.0815, 89.1693, 0);
    private final Pose shoot4Start = poseFactory.of(16, 46, 180);
    private final Pose shoot4 = poseFactory.of(34, 15, 90);
    private final Pose parkStart = poseFactory.of(34, 15, 90);
    private final Pose park = poseFactory.of(11, 97, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, garden()),
                follow(follower, path2()),
                follow(follower, shoot2()),
                follow(follower, flower1()),
                follow(follower, shoot3()),
                follow(follower, flower2()),
                follow(follower, shoot4()),
                follow(follower, park())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path garden() {
        return Paths.curve(start, gardenControl1, garden).linear(start, garden);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2Control2, shoot2).linear(shoot2Start, shoot2);
    }

    public Path flower1() {
        return Paths.line(flower1Start, flower1).linear(flower1Start, flower1);
    }

    public Path shoot3() {
        return Paths.line(shoot3Start, shoot3).linear(shoot3Start, shoot3);
    }

    public Path flower2() {
        return Paths.curve(flower2Start, flower2Control1, flower2).linear(flower2Start, flower2);
    }

    public Path shoot4() {
        return Paths.line(shoot4Start, shoot4).linear(shoot4Start, shoot4);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
