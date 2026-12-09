package org.firstinspires.ftc.teamcode.Path;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

public class PathTest1 {

    private final PoseFactory pf = PoseFactory.degrees();

    public Pose startPose = pf.of(52, 7, 180);

    public Path GARDEN, PATH2, SHOOT2, FLOWER1, SHOOT3, FLOWER2, SHOOT4, PARK;

    // ---- speed for each path (0.0 - 1.0, fraction of max velocity) ----
    public static final double GARDEN_SPEED = 0.8;
    public static final double PATH2_SPEED = 0.4;
    public static final double SHOOT2_SPEED = 0.8;
    public static final double FLOWER1_SPEED = 0.5;
    public static final double SHOOT3_SPEED = 1.0;
    public static final double FLOWER2_SPEED = 0.6;
    public static final double SHOOT4_SPEED = 1.0;
    public static final double PARK_SPEED = 1.0;

    public PathTest1() {

        Pose gardenStart = pf.of(52, 7, 180);
        Pose gardenEnd = pf.of(12.5, 22, 270); //12,18
        GARDEN = curve(gardenStart,
                pf.of(10.2092, 35.915, 270),
                gardenEnd)
                .linear(gardenStart, gardenEnd);
        Pose path2Start = pf.of(12.5, 22, 270);
        Pose path2End = pf.of(12.5, 19, 270); //10, 16
        PATH2 = line(path2Start, path2End)
                .linear(path2Start, path2End);

        Pose shoot2Start = pf.of(12.5, 19, 270);
        Pose shoot2End = pf.of(28, 140, 0);
        Pose seg1Start = pf.of(28, 140, 270);
        Pose seg1End = pf.of(28, 140, 270);
        Pose seg2Start = pf.of(28, 140, 270);
        Pose seg2End = pf.of(28, 140, 0);
        SHOOT2 = curve(shoot2Start,
                pf.of(18.9013, 62.7074, 0),
                pf.of(32.5786, 114.9741, 0),
                shoot2End)
                .heading(Interpolator.piecewise()
                        .until(0.8, Interpolator.linear(seg1Start, seg1End))
                        .until(1, Interpolator.linear(seg2Start, seg2End)));

        Pose flower1Start = pf.of(28, 140, 0);
        Pose flower1End = pf.of(35, 129, 90);
        FLOWER1 = line(flower1Start, flower1End)
                .linear(flower1Start, flower1End);

        Pose shoot3Start = pf.of(47, 127, 90);
        Pose shoot3End = pf.of(57, 127, 180);
        SHOOT3 = line(shoot3Start, shoot3End)
                .linear(shoot3Start, shoot3End);

        Pose flower2Start = pf.of(57, 127, 270);
        Pose flower2End = pf.of(16, 46, 180);
        FLOWER2 = curve(flower2Start,
                pf.of(19.0815, 89.1693, 180),
                flower2End)
                .linear(flower2Start, flower2End);

        Pose shoot4Start = pf.of(16, 46, 180);
        Pose shoot4End = pf.of(34, 15, 90);
        SHOOT4 = line(shoot4Start, shoot4End)
                .linear(shoot4Start, shoot4End);

        Pose parkStart = pf.of(34, 15, 90);
        Pose parkEnd = pf.of(11, 97, 180);
        PARK = line(parkStart, parkEnd)
                .linear(parkStart, parkEnd);
    }
}