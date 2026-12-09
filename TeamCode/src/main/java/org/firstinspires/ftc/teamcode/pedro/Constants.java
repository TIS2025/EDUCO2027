package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.Encoder;
import com.pedropathing.revhub.localizers.TwoWheelConfig;
import com.pedropathing.revhub.localizers.TwoWheelLocalizer;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.pedro.Tunner.Tunables;
import org.firstinspires.ftc.teamcode.pedro.imu.NavxIMU;

public class Constants {

    public static Follower create(HardwareMap h) {
        return new Follower(
                new TwoWheelLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(buildForesightConfig())   // always uses current Tunables
        );
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("leftFront");
        c.frontRightName.set("rightFront");
        c.backLeftName.set("leftRear");
        c.backRightName.set("rightRear");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static TwoWheelConfig localizerConfig = new TwoWheelConfig(c -> {
        c.xPodName.set("rightFront");
        c.yPodName.set("rightRear");
        c.imuName.set("navx");
        c.xPodOffset.set(3.6765130690951917);
        c.yPodOffset.set(0.875442216289385);
        c.forwardTicksToInches.set(7.162262789951185E-4);
        c.strafeTicksToInches.set(7.162978647268316E-4);
        c.xPodDirection.set(Encoder.REVERSE);
        c.yPodDirection.set(Encoder.REVERSE);
        c.imu.set(new NavxIMU());
    });

    // Rebuilt from Tunables every call
    public static ForesightConfig buildForesightConfig() {
        return new ForesightConfig(c -> {
            Controller fwdPrimary   = Controller.proportional(Tunables.forwardPrimaryP);
            Controller fwdSecondary = Controller.proportional(Tunables.forwardSecondaryP);
            Controller latPrimary   = Controller.proportional(Tunables.strafePrimaryP);
            Controller latSecondary = Controller.proportional(Tunables.strafeSecondaryP);

            c.forwardTranslational.set(
                    Controller.piecewise(fwdSecondary).put(Tunables.translationalSwitchError, fwdPrimary));
            c.strafeTranslational.set(
                    Controller.piecewise(latSecondary).put(Tunables.translationalSwitchError, latPrimary));

            c.coast.set(Controller.proportionalFeedforward(Tunables.coastFF));
            c.brake.set(Controller.proportionalFeedforward(Tunables.brakeFF));

            c.headingFeedback.set(Controller.proportional(Tunables.headingP));
            c.headingBrakeCoefficients.set(
                    Vector2D.cartesian(Tunables.headingBrakeX, Tunables.headingBrakeY));

            c.linearBrakeCoefficients.set(
                    Matrix.diag(Tunables.linearBrakeForward, Tunables.linearBrakeStrafe));
            c.quadraticBrakeCoefficients.set(
                    Matrix.diag(Tunables.quadraticBrakeForward, Tunables.quadraticBrakeStrafe));

            c.maxAchievableForwardVelocity.set(Tunables.maxForwardVelocity);
            c.maxAchievableStrafeVelocity.set(Tunables.maxStrafeVelocity);
            c.naturalForwardDeceleration.set(Tunables.forwardDeceleration);
            c.naturalStrafeDeceleration.set(Tunables.strafeDeceleration);
        });
    }
}