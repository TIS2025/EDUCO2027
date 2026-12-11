package org.firstinspires.ftc.teamcode.turrettracking;

import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;

/**
 * Where the robot is and how fast it moves - the only thing turret tracking needs from your drive code.
 *
 *   PoseSource.fromLocalizer(localizer)  - you only have a Pedro Localizer; tracking updates it every loop.
 *   PoseSource.fromFollower(follower)    - you use a Pedro Follower and call follower.update() yourself
 *                                          (Follower.update() already updates its localizer).
 *   PoseSource.fromLocalizer(localizer, false) - something else already calls localizer.update().
 */
public interface PoseSource {
    /** Called once per loop by TurretTracker. */
    void update();

    double x();
    double y();
    /** rad, CCW+ */
    double heading();
    /** Filtered field velocity (in/s) and angular velocity (rad/s). */
    double vx();
    double vy();
    double omega();

    void setPose(double x, double y, double heading);

    static PoseSource fromLocalizer(Localizer localizer) {
        return new LocalizerPoseSource(localizer, true);
    }

    static PoseSource fromLocalizer(Localizer localizer, boolean updateLocalizer) {
        return new LocalizerPoseSource(localizer, updateLocalizer);
    }

    static PoseSource fromFollower(Follower follower) {
        return new LocalizerPoseSource(follower.localizer, false);
    }
}
