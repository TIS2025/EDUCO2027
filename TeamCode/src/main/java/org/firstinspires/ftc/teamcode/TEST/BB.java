package org.firstinspires.ftc.teamcode.TEST;

import com.arcrobotics.ftclib.command.CommandScheduler;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;

@TeleOp
public class BB extends OpMode {

    public static Follower follower;
    private final RobotHardware robot = RobotHardware.getInstance();

    @Override
    public void init() {
        CommandScheduler.getInstance().reset();

        robot.init(hardwareMap);

//        follower = Constants.(hardwareMap);

    }

    @Override
    public void loop() {

        if (gamepad1.a){
            robot.feeder.setPower(0.5);
        }
        if (gamepad1.x){
            robot.feeder.setPower(-0.5);
        }

        telemetry.addData("front beam", robot.intakeBeam1.getState());
        telemetry.addData("mid beam", robot.intakeBeam2.getState());
        telemetry.addData("back beam", robot.intakeBeam3.getState());
        telemetry.update();

    }
}
