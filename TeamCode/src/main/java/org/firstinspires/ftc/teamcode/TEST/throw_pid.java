package org.firstinspires.ftc.teamcode.TEST;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.Hardware.VelocityPIDF;

@Config
@TeleOp
public class throw_pid extends LinearOpMode {

    public VelocityPIDF PIDF = new VelocityPIDF();
    public FtcDashboard dashboard;
    public static DcMotorEx roller;
    public static DcMotorEx roller1;

    public static DcMotorEx intake;
    public static DcMotorEx feeder;
    public static double velocity = 1400;

    public static double targetVelociry = 1400;

    public static double P = 16.5;
    public static double I = 0;
    public static double D = 0.05;
    public static double F = 11.8;

    public static double c = 0.32;
    public static double FE = 0.8;
    public static double IE = 0.8;
    public static double TR = 0.5;

    public static boolean t  = true;
    public static boolean t_out = true;

    ElapsedTime T = new ElapsedTime();
    public static int buffer = 100;
    public static double dt = 0;
    public static  boolean decider = false;
    public double timetaken = 0;

    private final RobotHardware robot = RobotHardware.getInstance();
    @Override
    public void runOpMode() throws InterruptedException {

        dashboard = FtcDashboard.getInstance();
        TelemetryPacket packet = new TelemetryPacket();

        roller = hardwareMap.get(DcMotorEx.class, "shooter1");
        roller.setDirection(DcMotorSimple.Direction.FORWARD);
        roller.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        roller.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        feeder = hardwareMap.get( DcMotorEx.class, "feeder");
        roller1 = hardwareMap.get(DcMotorEx.class, "shooter2");
        roller1.setDirection(DcMotorSimple.Direction.FORWARD);
        roller1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        roller1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        intake.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        feeder.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);
        feeder.setDirection(DcMotorEx.Direction.REVERSE);

        timetaken = 0;
        t = true;
        t_out = true;
        decider = false;
        dt = 0;

        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
//        follower = Constants.create(hardwareMap);


        waitForStart();
        while (opModeIsActive()){
            packet.put("Target Velocity", velocity);
            packet.put("Current Velocity", roller.getVelocity());
            packet.put("Current Velocity", roller1.getVelocity());

            dashboard.sendTelemetryPacket(packet);

            roller.setVelocityPIDFCoefficients(P,I,D,F);
            roller1.setVelocityPIDFCoefficients(P,I,D,F);

//            double power = PIDF.update(velocity, roller.getVelocity(), P, I, D, F, 0.2);



           if(gamepad1.a) {
               roller.setVelocity(velocity);
               roller1.setVelocity(velocity);
//               roller.setPower(power);
//               roller1.setPower(power);
           }

            if(gamepad1.y){

                robot.feeder.setPower(1);
                new WaitCommand(1000);
                robot.feeder.setPower(FE);
                robot.intake.setPower(IE);
            }
            if (gamepad1.dpad_left){
                robot.intake.setPower(IE);
                robot.feeder.setPower(FE);
            }
            if(gamepad1.dpad_right){
                robot.intake.setPower(0);
                robot.feeder.setPower(0);
            }
            if (gamepad1.dpad_up){
                robot.hood.setPosition(c);
                robot.turret1.setPosition(TR);
                robot.turret2.setPosition(TR);
            }

            if(gamepad1.left_trigger>0.3){
                robot.stopper.setPosition(0);
            }

            if (gamepad1.right_trigger>0.3){
                robot.stopper.setPosition(0.3);
            }

            if(gamepad1.back){
                robot.intake.setPower(0);
                robot.feeder.setPower(0);
                roller.setVelocity(0);
                roller1.setVelocity(0);
                robot.stopper.setPosition(0);
            }


            if(t){
                T.startTime();
                T.reset();
                t = false;
            }

            if((decider && roller.getVelocity()<targetVelociry-buffer)){
//                T.reset();
                dt = T.milliseconds();
                t_out = true;
            }

            telemetry.addData("ramp time ", timetaken);
            telemetry.addData("elapsed ",T.milliseconds());
            telemetry.addData("m1 curent", roller.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("m1 curent pose", roller.getCurrentPosition());
            telemetry.addData("m1 curent vel", roller.getVelocity());
            telemetry.addData("m1 curent vel", roller1.getVelocity());
            telemetry.addData("m2 curent", roller1.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("m2 curent pose", roller1.getCurrentPosition());
            telemetry.addData("m2 curent vel", roller1.getVelocity());

            telemetry.addData("velocity", velocity);
            telemetry.update();

        }

    }
}
