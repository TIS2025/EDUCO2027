package org.firstinspires.ftc.teamcode.turrettracking;

import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.robotcore.hardware.HardwareMap;

// EDIT: import YOUR robot's Pedro Constants class (the one with your localizer / follower settings).
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * The ONE place that connects turret tracking to your robot's odometry. Used by Turret Tuner and
 * TurretTrackingExample. In your own TeleOp you can skip this and pass your localizer / follower directly.
 */
public final class TurretSetup {
    private TurretSetup() {}

    public static PoseSource createPoseSource(HardwareMap hardwareMap) {
        // EDIT this line to build YOUR Pedro localizer, e.g.
        //   return PoseSource.fromLocalizer(Constants.createLocalizer(hardwareMap));     <- SB BioBuzz
        //   return PoseSource.fromFollower(Constants.createFollower(hardwareMap));       <- if you have a follower
        //       (with a follower, call follower.update() every loop yourself)
        // EDUCO: Constants has no createLocalizer(), so build the same TwoWheelLocalizer Constants.create() uses.
        return PoseSource.fromLocalizer(new TwoWheelLocalizer(hardwareMap, Constants.localizerConfig));
    }
}
