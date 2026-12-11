package org.firstinspires.ftc.teamcode.pedro.imu;

import com.pedropathing.revhub.localizers.CustomIMU;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.kauailabs.NavxMicroNavigationSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AxesOrder;
import org.firstinspires.ftc.robotcore.external.navigation.AxesReference;

/*
 * navX-Micro / navX2-Micro heading source for Pedro's TwoWheelLocalizer.
 *
 * Robot Configuration: add the navX on an I2C port as "navX Micro Navigation Sensor"
 * and name it the same as TwoWheelConfig.imuName (default "navx").
 *
 * The SDK driver already flips the navX yaw so counter-clockwise is positive, which is
 * what Pedro expects. If heading goes the wrong way (navX mounted upside down), pass
 * reversed = true.
 *
 * Drift fixes:
 *  - Update rate raised from the SDK default of 50 Hz to 200 Hz, so heading stays in step
 *    with the encoders the localizer reads every loop.
 *  - Waits for the navX startup calibration to really finish (robot must be still).
 *  - HEADING_SCALE corrects gyro scale error (see README, "Heading scale").
 */
public class NavxIMU implements CustomIMU {

    // navX calibrates itself on power up, keep the robot still during init
    public static double CALIBRATION_TIMEOUT_SECONDS = 10.0;

    // navX internal update rate, 4..200 Hz. SDK default is 50 Hz, which lags the encoders.
    public static int UPDATE_RATE_HZ = 200;

    // Multiplies every heading change. Spin the robot N full turns by hand and set
    // HEADING_SCALE = (N * 360) / degrees the navX reported. 1.0 = no correction.
    public static double HEADING_SCALE = 1.0;

    // true once the startup calibration finished before the timeout
    public static boolean calibrated = false;

    private final double direction;
    private NavxMicroNavigationSensor navx;

    // yaw is unwrapped (continuous) so HEADING_SCALE also works across the +-180 deg wrap
    private double lastRawYaw = 0.0;
    private double accumulatedYaw = 0.0;

    public NavxIMU() {
        this(false);
    }

    public NavxIMU(boolean reversed) {
        this.direction = reversed ? -1.0 : 1.0;
    }

    @Override
    public void initialize(HardwareMap hardwareMap, String name) {
        navx = hardwareMap.get(NavxMicroNavigationSensor.class, name);

        ElapsedTime timer = new ElapsedTime();
        while (navx.isCalibrating() && timer.seconds() < CALIBRATION_TIMEOUT_SECONDS) {
            if (!sleep(20)) break;
        }
        calibrated = !navx.isCalibrating();
        if (!calibrated) {
            RobotLog.ww("NavxIMU", "navX still calibrating after %.1f s, heading may jump or drift. "
                    + "Keep the robot still after power on and re-init.", CALIBRATION_TIMEOUT_SECONDS);
        }

        // Raise the update rate. initialize() also zeroes yaw on the navX, which takes a
        // few update cycles to show up, so wait before capturing the zero.
        NavxMicroNavigationSensor.Parameters parameters = new NavxMicroNavigationSensor.Parameters();
        parameters.updateRate = UPDATE_RATE_HZ;
        navx.initialize(parameters);
        sleep(100);

        resetYaw();
    }

    // radians, counter-clockwise positive
    @Override
    public double getHeading() {
        double raw = rawYaw();
        accumulatedYaw += wrap(raw - lastRawYaw);
        lastRawYaw = raw;
        return Angle.normalize(HEADING_SCALE * accumulatedYaw);
    }

    // navX has no yaw reset through the SDK driver, so zero it in software
    @Override
    public void resetYaw() {
        lastRawYaw = rawYaw();
        accumulatedYaw = 0.0;
    }

    private double rawYaw() {
        return direction * navx.getAngularOrientation(
                AxesReference.INTRINSIC, AxesOrder.ZYX, AngleUnit.RADIANS).firstAngle;
    }

    // to (-pi, pi]
    private static double wrap(double radians) {
        return Math.atan2(Math.sin(radians), Math.cos(radians));
    }

    private static boolean sleep(long ms) {
        try {
            Thread.sleep(ms);
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }
}
