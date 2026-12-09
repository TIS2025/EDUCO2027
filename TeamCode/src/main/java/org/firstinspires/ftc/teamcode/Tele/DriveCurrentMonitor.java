package org.firstinspires.ftc.teamcode.Tele;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.List;

/**
 * Reads and prints drivetrain motor current (amps), per motor and total, with peak tracking.
 *
 * Only uses the FTC SDK, so it works with Pedro Pathing 2.x, 3.x, or no Pedro at all.
 *
 * IMPORTANT: motor current is NOT included in a bulk read. Every getCurrent() call is its
 * own hub transaction and adds to your loop time. This class therefore samples at most once
 * every {@code periodMs} and serves the last values in between. Use periodMs = 0 to sample
 * every loop (fine for a test OpMode, avoid it in a competition loop).
 *
 * isOverCurrent() (the hub's current-alert flag) IS part of the bulk read, so
 * {@link #anyOverCurrent()} is cheap to call every loop when bulk caching is on.
 */
public class DriveCurrentMonitor {
    private final DcMotorEx[] motors;
    private final String[] labels;
    private final double[] amps;
    private final double[] peakAmps;
    private final double periodMs;
    private final ElapsedTime sampleTimer = new ElapsedTime();

    private double totalAmps = 0;
    private double peakTotalAmps = 0;
    private boolean hasSample = false;

    /**
     * @param motors   drive motors, in the same order as labels
     * @param labels   display names for telemetry
     * @param periodMs minimum time between hardware reads (e.g. 100 = 10 reads per second)
     */
    public DriveCurrentMonitor(List<DcMotorEx> motors, String[] labels, double periodMs) {
        if (motors.size() != labels.length) {
            throw new IllegalArgumentException("motors and labels must be the same length");
        }
        this.motors = motors.toArray(new DcMotorEx[0]);
        this.labels = labels.clone();
        this.amps = new double[this.motors.length];
        this.peakAmps = new double[this.motors.length];
        this.periodMs = periodMs;
    }

    /** Builds a monitor for a 4-motor mecanum drive straight from hardware map names. */
    public static DriveCurrentMonitor fromNames(HardwareMap hardwareMap, double periodMs,
                                                String frontLeft, String backLeft,
                                                String frontRight, String backRight) {
        List<DcMotorEx> list = java.util.Arrays.asList(
                hardwareMap.get(DcMotorEx.class, frontLeft),
                hardwareMap.get(DcMotorEx.class, backLeft),
                hardwareMap.get(DcMotorEx.class, frontRight),
                hardwareMap.get(DcMotorEx.class, backRight));
        return new DriveCurrentMonitor(list, new String[]{"FL", "BL", "FR", "BR"}, periodMs);
    }

    /**
     * Call once per loop. Reads current from the hub only when periodMs has elapsed.
     *
     * @return true if a fresh hardware sample was taken this loop
     */
    public boolean update() {
        if (hasSample && sampleTimer.milliseconds() < periodMs) return false;
        sampleTimer.reset();
        hasSample = true;

        totalAmps = 0;
        for (int i = 0; i < motors.length; i++) {
            amps[i] = motors[i].getCurrent(CurrentUnit.AMPS);
            peakAmps[i] = Math.max(peakAmps[i], amps[i]);
            totalAmps += amps[i];
        }
        peakTotalAmps = Math.max(peakTotalAmps, totalAmps);
        return true;
    }

    /** Prints the latest sample. Call update() first. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("--- Drive current (A) ---");
        for (int i = 0; i < motors.length; i++) {
            telemetry.addData(labels[i], "%.2f   peak %.2f", amps[i], peakAmps[i]);
        }
        telemetry.addData("Total", "%.2f   peak %.2f", totalAmps, peakTotalAmps);
    }

    /** Sets the hub's per-motor current alert threshold (used by isOverCurrent()). */
    public void setAlert(double alertAmps) {
        for (DcMotorEx motor : motors) motor.setCurrentAlert(alertAmps, CurrentUnit.AMPS);
    }

    /** True if any drive motor is above its alert threshold. Bulk-read, so cheap. */
    public boolean anyOverCurrent() {
        for (DcMotorEx motor : motors) {
            if (motor.isOverCurrent()) return true;
        }
        return false;
    }

    public void resetPeaks() {
        java.util.Arrays.fill(peakAmps, 0);
        peakTotalAmps = 0;
    }

    public double getAmps(int index) { return amps[index]; }
    public double getPeakAmps(int index) { return peakAmps[index]; }
    public double getTotalAmps() { return totalAmps; }
    public double getPeakTotalAmps() { return peakTotalAmps; }
}