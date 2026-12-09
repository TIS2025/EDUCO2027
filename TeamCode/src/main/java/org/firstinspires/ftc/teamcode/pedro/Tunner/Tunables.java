package org.firstinspires.ftc.teamcode.pedro.Tunner;

import com.acmerobotics.dashboard.config.Config;

@Config
public class Tunables {

    // ---------- Translational (forward) ----------
    public static double forwardPrimaryP   = 0.33325097217745475;
    public static double forwardSecondaryP = 0.12312732958959403;

    // ---------- Translational (strafe) ----------
    public static double strafePrimaryP   = 0.9266617486768975;
    public static double strafeSecondaryP = 0.3423767552781618;

    // Error (inches) where it switches from secondary to primary
    public static double translationalSwitchError = 2.5;

    // ---------- Feedforward ----------
    public static double coastFF = 0.010772561875296127;
    public static double brakeFF = 0.009156677594001707;

    // ---------- Heading ----------
    public static double headingP = 1.5902275587766322;
    public static double headingBrakeX = 0.009126568323655267;
    public static double headingBrakeY = 2.3875472861277757E-5;

    // ---------- Brake coefficients ----------
    public static double linearBrakeForward    = 0.10216058729635301;
    public static double linearBrakeStrafe     = 0.11704586073711659;
    public static double quadraticBrakeForward = 0.0026910744245308986;
    public static double quadraticBrakeStrafe  = 0.002625197332071454;

    // ---------- Velocity / deceleration ----------
    public static double maxForwardVelocity = 84.13809541549877;
    public static double maxStrafeVelocity  = 66.60888626172363;
    public static double forwardDeceleration = 35.50257884632342;
    public static double strafeDeceleration  = 57.96133370270676;

    public static double distance = 48; // inches
}