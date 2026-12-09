package org.firstinspires.ftc.teamcode.Hardware;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

public class RobotHardware {

    public static double voltage = 0.0;

    public VoltageSensor voltageSensor;

    public static DcMotorEx shooter1;
    public static DcMotorEx shooter2;

    public static DcMotorEx intake;
    public static DcMotorEx feeder;

    public static Servo turret1;

    public static Servo turret2;

    public static Servo hood;

    public static Servo flowerIntake;

    public static Servo stopper;

    public static CRServo flowerFeeder;

    public static Servo slider;

    public static Servo deployable;

    public DigitalChannel intakeBeam1;
    public DigitalChannel intakeBeam2;
    public DigitalChannel intakeBeam3;
    public DigitalChannel intakeBeam4;


    private static RobotHardware instance;

    public  boolean enabled;

    public static HardwareMap hardwareMap;

    public static RobotHardware getInstance(){
        if(instance == null){
            instance = new RobotHardware();
        }
        instance.enabled = true;
        return instance;
    }



    public void init(HardwareMap hardwareMap) {
        this.hardwareMap = hardwareMap;

        voltage = hardwareMap.voltageSensor.iterator().next().getVoltage();

        shooter1 = hardwareMap.get( DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        feeder = hardwareMap.get( DcMotorEx.class, "feeder");

        turret1 = hardwareMap.get(Servo.class, "turret1");

        turret2 = hardwareMap.get(Servo.class, "turret2");

        hood = hardwareMap.get(Servo.class, "hood");

        flowerIntake = hardwareMap.get(Servo.class, "flfeed");

        stopper = hardwareMap.get(Servo.class, "stopper");

        flowerFeeder = hardwareMap.get(CRServo.class, "flin");

        slider = hardwareMap.get(Servo.class, "slider");

        deployable = hardwareMap.get(Servo.class, "deploy");

        intakeBeam1 = hardwareMap.get(DigitalChannel.class, "in1");
        intakeBeam2 = hardwareMap.get(DigitalChannel.class, "in2");
        intakeBeam3 = hardwareMap.get(DigitalChannel.class, "in3");
        intakeBeam4 = hardwareMap.get(DigitalChannel.class, "in4");

        shooter1.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        shooter2.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        feeder.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
//
        shooter1.setDirection(DcMotorEx.Direction.REVERSE);
        shooter2.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);
        feeder.setDirection(DcMotorEx.Direction.REVERSE);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
    }

    public void resetEncoder(){
        shooter1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        intake.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        feeder.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
    }


}
