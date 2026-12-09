package org.firstinspires.ftc.teamcode.Tele;

import static org.firstinspires.ftc.teamcode.Sequence.test.Shooter;
import static org.firstinspires.ftc.teamcode.Sequence.test.ShooterSlow;
import static org.firstinspires.ftc.teamcode.Sequence.test.feed;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeFront;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeFrontSlow;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeReverse;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeStop;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;

@TeleOp
public class simple_tele extends CommandOpMode {

    IntakeSubsystem intake;
    public Pose startPose = new Pose(72, 0, 0);
    public static Follower follower;
    private final RobotHardware robot = RobotHardware.getInstance();
    @Override
    public void initialize() {

        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);

        intake = new IntakeSubsystem(robot);

    }

    public void run(){
            CommandScheduler.getInstance().run();
        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                - gamepad1.left_stick_x*1.25,
                - gamepad1.right_stick_x,
                0
//                    follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        if (gamepad1.left_bumper){
            schedule(new SequentialCommandGroup(
                    intakeFront(intake)
            ));
        }

        if (gamepad1.dpad_left){
            schedule(new SequentialCommandGroup(
                    intakeReverse(intake)
            ));
        }

        if (gamepad1.dpad_down){
            schedule(new SequentialCommandGroup(
                    intakeStop(intake)
            ));
        }

        if (gamepad1.a){
            schedule(new SequentialCommandGroup(
                    intakeFrontSlow(intake)
            ));
        }

        if(gamepad1.left_trigger>0.3) {
            schedule(new SequentialCommandGroup(
                    Shooter(intake)
//                    new InstantCommand(()-> robot.turret1.setPosition(0.5)),
//                    new InstantCommand(()-> robot.turret2.setPosition(0.5))
            ));
        }

        if (gamepad1.right_trigger>0.3){
            schedule(new SequentialCommandGroup(
                    ShooterSlow(intake)
//                    new InstantCommand(()-> robot.turret1.setPosition(0.5)),
//                    new InstantCommand(()-> robot.turret2.setPosition(0.5))
            ));
        }

        if (gamepad1.right_bumper){
            schedule(new SequentialCommandGroup(
                    feed(intake),
                    new WaitCommand(800),
                    intakeStop(intake)

            ));
        }


//        if (gamepad1.dpad_up){
//            schedule(new SequentialCommandGroup(
//                    FLowerSLiderHigh(intake)
//            ));
//        }
//
//        if (gamepad1.y){
//            schedule(new SequentialCommandGroup(
//                    FLowerSLiderLow(intake)
//            ));
//        }
//
//        if (gamepad1.b){
//            schedule(new SequentialCommandGroup(
//                    FLowerFeeder(intake)
//            ));
//        }
//
//        if (gamepad1.start){
//            schedule(new SequentialCommandGroup(
//                    IntakeForFlower(intake)
//            ));
//        }

        telemetry.addLine("FL | Pos: " + robot.intake.getCurrentPosition()
                + " | Vel: " + robot.intake.getVelocity()
                + " | Curr: " + robot.intake.getCurrent(CurrentUnit.AMPS));
        telemetry.addLine("FL | Pos: " + robot.intake.getCurrentPosition()
                + " | Vel: " + robot.feeder.getVelocity()
                + " | Curr: " + robot.feeder.getCurrent(CurrentUnit.AMPS));
        telemetry.addLine("FL | Pos: " + robot.shooter1.getCurrentPosition()
                + " | Vel: " + robot.shooter1.getVelocity()
                + " | Curr: " + robot.shooter1.getCurrent(CurrentUnit.AMPS));
        telemetry.addLine("FL | Pos: " + robot.shooter2.getCurrentPosition()
                + " | Vel: " + robot.shooter2.getVelocity()
                + " | Curr: " + robot.shooter2.getCurrent(CurrentUnit.AMPS));
        telemetry.update();


    }
}
