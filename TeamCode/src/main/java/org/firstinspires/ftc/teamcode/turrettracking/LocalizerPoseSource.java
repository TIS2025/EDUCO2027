package org.firstinspires.ftc.teamcode.turrettracking;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/** PoseSource on a Pedro Pathing 3 Localizer, with a low-pass filter on the (jumpy) velocity. */
class LocalizerPoseSource implements PoseSource {
    private final Localizer localizer;
    private final boolean updateLocalizer;
    private MotionState state;
    private double vx, vy, omega;

    LocalizerPoseSource(Localizer localizer, boolean updateLocalizer) {
        this.localizer = localizer;
        this.updateLocalizer = updateLocalizer;
        state = localizer.state();
    }

    @Override
    public void update() {
        if (updateLocalizer) localizer.update();
        state = localizer.state();
        Velocity v = state.velocity();
        double a = TurretConfig.VEL_ALPHA;
        vx = a * v.vx + (1 - a) * vx;
        vy = a * v.vy + (1 - a) * vy;
        omega = a * v.omega + (1 - a) * omega;
    }

    @Override public double x() { return state.pose().x(); }
    @Override public double y() { return state.pose().y(); }
    @Override public double heading() { return state.pose().heading(); }
    @Override public double vx() { return vx; }
    @Override public double vy() { return vy; }
    @Override public double omega() { return omega; }

    @Override
    public void setPose(double x, double y, double heading) {
        localizer.setPose(new Pose(x, y, heading));
        state = localizer.state();
        vx = vy = omega = 0;
    }
}
