package org.firstinspires.ftc.teamcode.driveCommand;

import static com.pedropathing.api.Paths.line;

import com.arcrobotics.ftclib.command.CommandBase;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

public class PathCommand extends CommandBase {

    private static final double FULL_SPEED = 1.0;

    private final Follower follower;
    private final Path path;
    private final double speed;          // 0.0 - 1.0 (fraction of max achievable velocity)
    private final boolean holdAtEnd;
    private final String side;
    private final double timeoutSeconds;

    private final ElapsedTime timer = new ElapsedTime();
    private boolean started = false;

    // ---- basic ----
    public PathCommand(Follower follower, Path path) {
        this(follower, path, FULL_SPEED, true, "null", Double.POSITIVE_INFINITY);
    }

    public PathCommand(Follower follower, Path path, double timeoutSeconds) {
        this(follower, path, FULL_SPEED, true, "null", timeoutSeconds);
    }

    public PathCommand(Follower follower, Path path, String side) {
        this(follower, path, FULL_SPEED, true, side, Double.POSITIVE_INFINITY);
    }

    public PathCommand(Follower follower, Path path, String side, double timeoutSeconds) {
        this(follower, path, FULL_SPEED, false, side, timeoutSeconds);
    }

    // ---- with speed ----
    // follower, path, speed, timeout
    public PathCommand(Follower follower, Path path, double speed, double timeoutSeconds) {
        this(follower, path, speed, true, "null", timeoutSeconds);
    }

    // follower, path, speed, side, timeout
    public PathCommand(Follower follower, Path path, double speed, String side, double timeoutSeconds) {
        this(follower, path, speed, false, side, timeoutSeconds);
    }

    // ---- full ----
    public PathCommand(Follower follower, Path path, double speed,
                       boolean holdAtEnd, String side, double timeoutSeconds) {
        this.follower = follower;
        this.path = path;
        this.speed = Math.max(0.0, Math.min(1.0, speed));
        this.holdAtEnd = holdAtEnd;
        this.side = side;
        this.timeoutSeconds = timeoutSeconds;
    }

    /** Pedro 3: speed is a per-path modifier. It reverts itself when the path ends. */
    private Path withSpeed() {
        if (speed >= FULL_SPEED) {
            return path;   // default = no cap
        }
//        return path.with(Constants.ForesightConfig.maxPathSpeed.at(speed));
        return path.with(Constants.buildForesightConfig().maxPathSpeed.at(speed));
    }

    @Override
    public void initialize() {
        timer.reset();
        follower.follow(withSpeed());
        started = true;
    }

    @Override
    public boolean isFinished() {
        return started &&
                (follower.atParametricEnd() || timer.seconds() >= timeoutSeconds);
    }

    @Override
    public void end(boolean interrupted) {
        boolean timedOut = timer.seconds() >= timeoutSeconds;

        if (timedOut || interrupted || holdAtEnd) {
            follower.hold(follower.pose());
        } else if (side.equalsIgnoreCase("RED")) {
            PedroHold.holdRed(follower);
        } else if (side.equalsIgnoreCase("BLUE")) {
            PedroHold.holdBlue(follower);
        } else {
            follower.hold(follower.pose());
        }
    }

    public static class PedroHold {
        public static void holdRed(Follower follower) {
            Pose p = follower.pose();
            follower.follow(line(p, new Pose(135, 62)).heading(Interpolator.constant(p.heading())));
        }

        public static void holdBlue(Follower follower) {
            Pose p = follower.pose();
            follower.follow(line(p, new Pose(17.5, 60)).heading(Interpolator.constant(p.heading())));
        }
    }
}