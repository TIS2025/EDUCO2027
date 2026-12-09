package org.firstinspires.ftc.teamcode.TEST;

import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp
public class get_values extends CommandOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    public static Follower follower;
    public static double turret1 = 0.5;
    public static double turret2 = 0.5;

    @Override
    public void initialize() {

//        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);



            robot.hood.setPosition(0.5);
//            robot.stopper.setPosition(0);
//            robot.slider.setPosition(0.6);
            robot.deployable.setPosition(0.5);
//            robot.flowerIntake.setPosition(0.5);c
            robot.turret1.setPosition(turret1);
            robot.turret2.setPosition(turret2);


    }

    public void run(){
//        CommandScheduler.getInstance().run();

        if (gamepad1.a) {
            robot.hood.setPosition(robot.hood.getPosition() + 0.0001);
        }

        if (gamepad1.b) {
            robot.hood.setPosition(robot.hood.getPosition() - 0.0001);
        }

        if (gamepad1.x) {
            robot.slider.setPosition(robot.slider.getPosition() + 0.0001);
        }

        if (gamepad1.y) {
            robot.slider.setPosition(robot.slider.getPosition() - 0.0001);
        }

        if (gamepad2.x) {
            robot.shooter1.setVelocity(robot.shooter1.getVelocity() + 50);
            robot.shooter1.setVelocity(robot.shooter1.getVelocity() + 50);
        }

        if (gamepad2.y) {
            robot.shooter2.setVelocity(robot.shooter2.getVelocity() - 50);
            robot.shooter2.setVelocity(robot.shooter2.getVelocity() - 50);
        }

        if (gamepad1.dpad_up) {
            robot.flowerIntake.setPosition(robot.flowerIntake.getPosition() + 0.001);
        }

        if (gamepad1.dpad_down) {
            robot.flowerIntake.setPosition(robot.flowerIntake.getPosition() - 0.001);
        }

        if(gamepad2.dpad_left){
            robot.turret1.setPosition(turret1 + 0.02);
            robot.turret2.setPosition(turret2);
        }
//        if (gamepad2.dpad_left) {
//            robot.turret1.setPosition(robot.turret1.getPosition() + 0.001);
//            robot.turret2.setPosition(robot.turret2.getPosition() + 0.001);
//        }
//
//        if (gamepad2.dpad_right) {
//            robot.turret1.setPosition(robot.turret1.getPosition() - 0.001);
//            robot.turret2.setPosition(robot.turret2.getPosition() - 0.001);
//        }

        if (gamepad1.dpad_left) {
            robot.stopper.setPosition(robot.stopper.getPosition() + 0.001);
        }

        if (gamepad1.dpad_right) {
            robot.stopper.setPosition(robot.stopper.getPosition() - 0.001);
        }


        if (gamepad2.dpad_up) {
            robot.deployable.setPosition(robot.deployable.getPosition() + 0.001);
        }

        if (gamepad2.dpad_down) {
            robot.deployable.setPosition(robot.deployable.getPosition() - 0.001);
        }



        telemetry.addData("Hood pos", robot.hood.getPosition());
        telemetry.addData("slider pos", robot.slider.getPosition());
        telemetry.addData("shooter1 pos", robot.shooter1.getVelocity());
        telemetry.addData("shooter2 pos", robot.shooter2.getVelocity());
        telemetry.addData("flowerIntake pos", robot.flowerIntake.getPosition());
//        telemetry.addData("turret1 pos", robot.turret1.getPosition());
//        telemetry.addData("turret2 pos", robot.turret2.getPosition());
        telemetry.addData("stopper", robot.stopper.getPosition());
        telemetry.addData("deployable", robot.deployable.getPosition());
        telemetry.update();

        //0.79 high
        //0.63 slider bottom

        //0.2
        //0  hood

        //0 stop
        //0.3


        //0.8 open
        //0.25 feed flower



        //0.7 deploy up
        //0.26 down

        //0.32 max
        //0.5 down hood



    }
}
