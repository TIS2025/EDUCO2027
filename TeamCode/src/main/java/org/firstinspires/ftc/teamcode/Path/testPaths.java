package org.firstinspires.ftc.teamcode.Path;//package org.firstinspires.ftc.teamcode.Path;
//
//import com.pedropathing.api.Paths;
//
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//
//public class testPaths {
//
//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    public final Pose start = poseFactory.of(52, 8, 180);
//    private final Pose path1 = poseFactory.of(10, 21.5, 270);
//    private final Pose path1Control1 = poseFactory.of(23.5281, 32.9415, 0);
//    private final Pose point2 = poseFactory.of(40, 128, 360);
//    private final Pose point2Segment1Start = poseFactory.of(40, 128, 270);
//    private final Pose point2Segment1End = poseFactory.of(40, 128, 250);
//    private final Pose point2Segment2Start = poseFactory.of(40, 128, 250);
//    private final Pose point2Segment2End = poseFactory.of(40, 128, 250);
//    private final Pose point2Segment3Start = poseFactory.of(40, 128,40, 128,, 250);
//    private final Pose point2Segment3End = poseFactory.of(40, 128, 0);
//
//    public Path path1() {
//        return Paths.curve(start, path1Control1, path1).linear(start, path1);
//    }
//
//    public Path path2() {
//        return Paths.line(path1, point2).heading(Interpolator.piecewise().until(0.2, Interpolator.linear(point2Segment1Start, point2Segment1End)).until(0.75, Interpolator.linear(point2Segment2Start, point2Segment2End)).until(1, Interpolator.linear(point2Segment3Start, point2Segment3End)));
//    }
//}


//import com.pedropathing.api.Paths;
//import com.pedropathing.api.PoseFactory;
//import com.pedropathing.math.Pose;
//import com.pedropathing.paths.Path;
//import com.pedropathing.paths.interpolator.Interpolator;
//
//public class testPaths {
//
//    public static final PoseFactory POSES = PoseFactory.degrees();
//
//    public static final Pose START = POSES.of(52, 8, 180);
//    private static final Pose POINT_1 = POSES.of(10, 21, 270);
//    private static final Pose POINT_2 = POSES.of(40, 136, 0);
//
//    public Path path1() {
//        return Paths.curve(START, POSES.of(23.5281, 32.9415, 0), POINT_1)
//                .linear(START, POINT_1);
//    }
//
//    public Path path2() {
//        Pose turnMid = POSES.of(36, 122.6571, 250);
//
//        Interpolator heading = Interpolator.piecewise()
//                .until(0.20, Interpolator.linear(POSES.of(40, 136, 270), turnMid)) // 270° -> 250°
//                .until(0.75, Interpolator.linear(turnMid, turnMid))                     // hold 250°
//                .until(1.00, Interpolator.linear(turnMid, POINT_2));                    // 250° -> 0°
//
//        return Paths.line(POINT_1, POINT_2).heading(heading);
//    }
//}




import static com.pedropathing.paths.interpolator.Interpolator.linear;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;


public class testPaths {

    private static final PoseFactory POSES = PoseFactory.degrees();

    public static final Pose START   = POSES.of(52, 8, 180);
    private static final Pose POINT_11 = POSES.of(14, 18, 280);
    private static final Pose POINT_1 = POSES.of(13, 18, 280);
    private static final Pose POINT_2 = POSES.of(42, 136, 15 );
    private static final Pose POINT_3 = POSES.of(10, 116, 0);

    public Path path11() {
        return Paths.curve(START, POSES.of(23.5281, 32.9415, 0), POINT_11)
                .linear(START, POINT_11);
    }
    public Path path1() {
        return Paths.line(POINT_11, POINT_1)
                .linear(POINT_11, POINT_1);
    }

    public Path path2() {
        Pose turnMid = POSES.of(30, 126, 250);

        Interpolator heading = Interpolator.piecewise()
                .until(0.20, linear(POSES.of(42, 136, 270), turnMid)) // 270° -> 250°
                .until(0.75, linear(turnMid, turnMid))                // hold 250°
                .until(1.00, linear(turnMid, POINT_2));               // 250° -> 0°

        return Paths.line(POINT_1, POINT_2).heading(heading);
    }

    public Path path3() {
            return Paths.curve(POINT_2, POSES.of(7.9493, 129.5134, 15), POINT_3)
                .linear(POINT_2, POINT_3);
    }

    public Path path4() {
        return Paths.curve(POINT_3, POSES.of(45.5595, 122.4182, 0), POINT_2)
                .linear(POINT_3, POINT_2);
    }
}




