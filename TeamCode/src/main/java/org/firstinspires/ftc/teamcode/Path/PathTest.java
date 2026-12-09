package org.firstinspires.ftc.teamcode.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class PathTest {

    private final PoseFactory pf = PoseFactory.degrees();

    public Pose startPose = pf.of(55, 7, 180);

    public Path PATH1, GARDEN_INTAKE, SHOOT2, PARK;

    // ---- speed for each path (0.0 - 1.0, fraction of max velocity) ----
    public static final double PATH1_SPEED = 1.0;
    public static final double GARDEN_INTAKE_SPEED = 0.4;
    public static final double SHOOT2_SPEED = 0.8;
    public static final double PARK_SPEED = 1.0;

    public PathTest() {

        Pose path1Start = pf.of(55, 7, 180);
        Pose path1End = pf.of(13, 18, 270);
        PATH1 = curve(path1Start,
                pf.of(14.7601, 26.2617, 270),
                path1End)
                .linear(path1Start, path1End);

        Pose gardenIntakeStart = pf.of(13, 18, 270);
        Pose gardenIntakeEnd = pf.of(13, 13, 270);
        GARDEN_INTAKE = line(gardenIntakeStart, gardenIntakeEnd)
                .linear(gardenIntakeStart, gardenIntakeEnd);

        Pose shoot2Start = pf.of(13, 13, 270);
        Pose shoot2End = pf.of(56, 128, 180);
        SHOOT2 = curve(shoot2Start,
                pf.of(28.6599, 37.5518, 180),
                pf.of(18.266, 95.4568, 180),
                shoot2End)
                .linear(shoot2Start, shoot2End);

        Pose parkStart = pf.of(56, 128, 180);
        Pose parkEnd = pf.of(13, 116.0193, 180);
        PARK = line(parkStart, parkEnd)
                .linear(parkStart, parkEnd);
    }
}