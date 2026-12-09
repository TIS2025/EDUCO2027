package org.firstinspires.ftc.teamcode.Path;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class testPaths2 {

    private static final PoseFactory POSES = PoseFactory.degrees();

    public static final Pose START = POSES.of(59, 134, 270);
    private static final Pose END   = POSES.of(3, 110, 180);

    public Path path1() {
        return Paths.curve(START, POSES.of(63.8494, 111.8391, 270), END)
                .linear(START, END);
    }
}