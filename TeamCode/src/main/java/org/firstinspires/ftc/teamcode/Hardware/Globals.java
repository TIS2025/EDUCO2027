package org.firstinspires.ftc.teamcode.Hardware;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Globals {

    public static double P = 85;//75;
    public static double I = 0;
    public static double D = 0.07;//0.05;
    public static double F = 10.3;
    public static double step = 0.1;
    public static double batVoltage = 13.3;
    public static double GetMotorVal1 = 0;
    public static double GetMotorVal2 = 0;
    public static double voltage = 12;
    public static double NOMINAL_VOLTAGE = 12;

    public static double IP_INIT = 0;
    public static double IP_FAST = 0.9;
    public static double IP_SLOW = 0.5;
    public static double IP_REVERSE = -0.8;

    public static double FP_INIT = 0;
    public static double FP_REVERSE = -0.8;
    public static double FP_FAST = 0.9;
    public static double FP_SLOW = 0.5;

    public static double FR_STOP = 0;
    public static double FR_FAST = 1;
    public static double FR_SLOW = 0.5;

    public static double F_INIT = 0.8;
    public static double F_FEED = 0.25;

    public static double R_INIT = 0.59;
    public static double R_HIGH = 0.73;

    public static double ST_INIT = 0;
    public static double ST_FULL = 0.3;

    public static double SH_INIT = 0;
    public static double SH_FAST = 2025;
    public static double SH_SLOW = 2025;

    public static double HO_FAST = 0.38;
    public static double HO_SLOW = 0.38;

    public static double FPD_INIT = 0.05;
    public static double FPD_LOW = 0.59;
    public static boolean SHOOTER_VOLTAGE_COMP = true;
    public static double SHOOTER_NOMINAL_VOLTAGE = 12;
    public static double SHOOTER_VOLTAGE_READ_MS = 250;     // how often to read the battery
    public static double SHOOTER_VOLTAGE_SMOOTHING = 0.5;


}
