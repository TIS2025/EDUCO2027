package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.Hardware.Globals.SHOOTER_NOMINAL_VOLTAGE;
import static org.firstinspires.ftc.teamcode.Hardware.Globals.SHOOTER_VOLTAGE_COMP;
import static org.firstinspires.ftc.teamcode.Hardware.Globals.SHOOTER_VOLTAGE_READ_MS;
import static org.firstinspires.ftc.teamcode.Hardware.Globals.SHOOTER_VOLTAGE_SMOOTHING;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Hardware.Globals;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.Hardware.VelocityPIDF;

public class IntakeSubsystem extends SubsystemBase {

    public VelocityPIDF PIDF = new VelocityPIDF();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private double batteryVoltage ;
    private RobotHardware robot;

    public VoltageSensor voltageSensor;


    private HardwareMap hardwareMap = RobotHardware.hardwareMap;
    private double readBatteryVoltage() {
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (v > 0) lowest = Math.min(lowest, v);
        }
        if (lowest == Double.POSITIVE_INFINITY) return 0;
        return lowest;
    }
    public double getBatteryVoltage() { return batteryVoltage; }


    public IntakeSubsystem(RobotHardware robot){
        this.robot = robot;
        batteryVoltage = readBatteryVoltage();
    }

    public IntakeSubsystem(RobotHardware robot, HardwareMap hardwareMap){
        this.robot = robot;
        this.voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    private double getVoltageScale() {
        if (SHOOTER_VOLTAGE_COMP && batteryVoltage > 6.0) return SHOOTER_NOMINAL_VOLTAGE / batteryVoltage;
        return 1.0;
    }

    private void updateBatteryVoltage() {
        if (voltageTimer.milliseconds() < SHOOTER_VOLTAGE_READ_MS) return;
        voltageTimer.reset();

        double reading = readBatteryVoltage();
        if (reading <= 0) return;

        if (batteryVoltage > 0) {
            double a = Range.clip(SHOOTER_VOLTAGE_SMOOTHING, 0, 1);
            batteryVoltage = a * reading + (1 - a) * batteryVoltage;
        } else {
            batteryVoltage = reading;
        }
    }

    public enum IntakePollenState{
        INIT,
        SLOW,
        FAST,
        REVERSE
    }

    public enum FeederPollenState{
        INIT,
        REVERSE,
        SLOW,
        FAST
    }

    public enum FlowerRampState{
        FAST,
        SLOW,
        STOP
    }

    public enum StopperState{
        INIT,
        FULL
    }

    public enum FlowerState {
        INIT,
        FEED
    }

    public enum RampState{
        INIT,
        HIGH
    }

    public enum ShootState{
        INIT,
        MIN,
        SLOW,
        FAST
    }

    public enum HoodState{
        FAST,
        Slow
    }

    public enum FlowerPollen{
        LOW,
        INIT
    }

    public enum Slider{
        FAST,
        LOW
    }

    public enum FlowerFeed{
        INIT,
        FEED
    }

    //TODO Intake
    public IntakePollenState IPState = IntakePollenState.INIT;
    public FeederPollenState FPState = FeederPollenState.INIT;
    public StopperState STState = StopperState.INIT;
    public FlowerPollen FPDState = FlowerPollen.INIT;

    public void updateState (IntakePollenState state){

        this.IPState = state;
        double power = Globals.IP_INIT;
        switch(state){
            case INIT:
                power = Globals.IP_INIT;
                break;

            case FAST:
                power = Globals.IP_FAST;
                break;

            case SLOW:
                power = Globals.IP_SLOW;
                break;

            case REVERSE:
                power = Globals.IP_REVERSE;
                break;
        }

    robot.intake.setPower(power);


    }

    public void updateState (FeederPollenState state){

        this.FPState = state;
        double power = Globals.FP_INIT;
        switch(state){
            case INIT:
                power = Globals.FP_INIT;
                break;

            case REVERSE:
                power = Globals.FP_REVERSE;
                break;

            case FAST:
                power = Globals.FP_FAST;
                break;

            case SLOW:
                power = Globals.FP_SLOW;
                break;
        }

    robot.feeder.setPower(power);

    }

    public void updatestate(StopperState state){
        this.STState = state;
        double power = Globals.ST_INIT;
        switch (state){
            case INIT:
                power = Globals.ST_INIT;
                break;

            case FULL:
                power = Globals.ST_FULL;
                break;
        }
        robot.stopper.setPosition(power);
    }

    public void updatestate(FlowerPollen state){
        this.FPDState = state;
        double power = Globals.FPD_INIT;
        switch (state){
            case INIT:
                power = Globals.FPD_INIT;
                break;

            case LOW:
                power = Globals.FPD_LOW;
                break;
        }
        robot.deployable.setPosition(power);
    }

    public Command PollenIntake(IntakePollenState state){
        return new InstantCommand(()-> updateState(state));
    }

    public Command PollenFeeder(FeederPollenState state){
        return new InstantCommand(()-> updateState(state));
    }

    public Command Stopper(StopperState state){
        return new InstantCommand(()-> updatestate(state));
    }

    public Command FlowerPollen(FlowerPollen state){
        return new InstantCommand(()-> updatestate(state));
    }



    //TODO Flower
    public FlowerRampState FRState = FlowerRampState.STOP;
    public FlowerState FState = FlowerState.INIT;
    public RampState RState = RampState.INIT;

    public void updatestate(FlowerRampState state){
        this.FRState = state;
        double power = Globals.FR_STOP;
        switch(state){
            case STOP:
                power = Globals.FR_STOP;
                break;

            case FAST:
                power = Globals.FR_FAST;
                break;

            case SLOW:
                power = Globals.FR_SLOW;
                break;
        }

    robot.flowerFeeder.setPower(power);

    }

    public void updatestate(FlowerState state){
        this.FState = state;
        double power = Globals.F_INIT;
        switch (state){
            case INIT:
                power = Globals.F_INIT;
                break;

            case FEED:
                power = Globals.F_FEED;
                break;
        }

    robot.flowerIntake.setPosition(power);

    }

    public void updatestate(RampState state){
        this.RState = state;
        double power = Globals.R_INIT;
        switch (state){
            case INIT:
                power = Globals.R_INIT;
                break;

            case HIGH:
                power = Globals.R_HIGH;
                break;
        }

        robot.slider.setPosition(power);

    }

    public Command FlowerIntake(FlowerRampState state){
        return new InstantCommand(()-> updatestate(state));
    }

    public Command FlowerFeed(FlowerState state){
        return new InstantCommand(()-> updatestate(state));
    }

    public Command Slider(RampState state){
        return new InstantCommand(()-> updatestate(state));
    }



    //TODO Shooter
    public ShootState ShState = ShootState.INIT;
    public HoodState HoState = HoodState.FAST;

    public void updateState (ShootState state) {
//        updateBatteryVoltage();
        this.ShState = state;
        double power = Globals.SH_INIT;
        switch (state) {
            case INIT:
                power = Globals.SH_INIT;
                break;

            case FAST:
                power = Globals.SH_FAST;
                break;

            case SLOW:
                power = Globals.SH_SLOW;
                break;
        }
//        robot.shooter1.setVelocityPIDFCoefficients(Globals.P,Globals.I,Globals.D,Globals.F);
//        robot.shooter2.setVelocityPIDFCoefficients(Globals.P,Globals.I,Globals.D,Globals.F);

//        robot.shooter1.setVelocity(power*getVoltageScale());
//        robot.shooter2.setVelocity(power*getVoltageScale());\

        robot.shooter1.setVelocity(power);
        robot.shooter2.setVelocity(power);

//        double out1 = PIDF.update(power,Globals.GetMotorVal1,Globals.P,Globals.I,Globals.D,Globals.F,0.2);
//        double out2 = PIDF.update(power,Globals.GetMotorVal2,Globals.P,Globals.I,Globals.D,Globals.F,0.2);
//
//        double comp = Globals.voltage > 1 ? Globals.NOMINAL_VOLTAGE / voltage : 1;
//
//        power = Range.clip(out1 * comp, 0, 1);
//
//        robot.shooter1.setPower(power);
//        robot.shooter2.setPower(power);

    }

    private double lastVoltage = 0;
    public void updatePIDF() {
        double voltage = voltageSensor.getVoltage();
        if (Math.abs(voltage - lastVoltage) > Globals.step) { // 0.15
            double compensatedF = Globals.F * Globals.batVoltage / voltage; // 13
            robot.shooter1.setVelocityPIDFCoefficients(Globals.P, Globals.I, Globals.D, compensatedF);
            robot.shooter2.setVelocityPIDFCoefficients(Globals.P, Globals.I, Globals.D, compensatedF);
            lastVoltage = voltage;
        }
    }

    public void updateState (HoodState state){
        this.HoState = state;
        double power = Globals.HO_FAST;
        switch (state){
            case FAST:
                power = Globals.HO_FAST;
                break;

            case Slow:
                power = Globals.HO_SLOW;
                break;
        }

        robot.hood.setPosition(power);
    }

    public Command Shooter(ShootState state){
        return new InstantCommand(()-> updateState(state));
    }

    public Command Hood(HoodState state){
        return new InstantCommand(()-> updateState(state));
    }
}
