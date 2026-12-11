package org.firstinspires.ftc.teamcode.Tele;


import static org.firstinspires.ftc.teamcode.Sequence.test.FlowerPollenInput;
import static org.firstinspires.ftc.teamcode.Sequence.test.FlowerPollenStop;
import static org.firstinspires.ftc.teamcode.Sequence.test.Init;
import static org.firstinspires.ftc.teamcode.Sequence.test.Shooter;
import static org.firstinspires.ftc.teamcode.Sequence.test.ShooterSlow;
import static org.firstinspires.ftc.teamcode.Sequence.test.ShooterStop;
import static org.firstinspires.ftc.teamcode.Sequence.test.feed;
import static org.firstinspires.ftc.teamcode.Sequence.test.feederReverse;
import static org.firstinspires.ftc.teamcode.Sequence.test.feederStop;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeFront;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeReverse;
import static org.firstinspires.ftc.teamcode.Sequence.test.intakeStop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Globals;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.WaitForSensorCommand;

import java.util.List;

@TeleOp
public class Tele_V5 extends CommandOpMode {

    public boolean left_bumper_Prev = false;
    public boolean right_trigger_Prev = false;
    public boolean dpad_down_Prev = false;

    ElapsedTime looptime = new ElapsedTime();
    DriveSlewRateLimiter slew;
    public int intake_flage = 0;
    IntakeSubsystem intake;
    public Pose startPose = new Pose(72, 0, 0);
    public static Follower follower;
    private final RobotHardware robot = RobotHardware.getInstance();
    public List<LynxModule> allHubs;

    FtcDashboard dashboard;


    @Override
    public void initialize() {

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);

        slew = new DriveSlewRateLimiter();

        intake = new IntakeSubsystem(robot, hardwareMap);

        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        schedule(new SequentialCommandGroup(
                Init(intake),
                new InstantCommand(() -> robot.turret1.setPosition(0.52)),
                new InstantCommand(() -> robot.turret2.setPosition(0.52))
//                new InstantCommand(()-> robot.turret1.setPosition(0.3)),
//                new InstantCommand(()-> robot.turret2.setPosition(0.3))
        ));

    }

    @Override
    public void run() {
        looptime.reset();

        intake.updatePIDF();

        CommandScheduler.getInstance().run();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }
//        DrivePowers powers = ManualDrive.fieldCentric(
//                -gamepad1.left_stick_y,
//                -gamepad1.left_stick_x,
//                -gamepad1.right_stick_x * 0.7,
//                0
////                    follower.pose().heading()
//        );
//        follower.manual(powers);
//        follower.update();

        // in run(), replace the drive block
        slew.calculate(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        DrivePowers powers = ManualDrive.fieldCentric(
                slew.forward(), slew.strafe(), slew.turn(),
//                follower.pose().heading()
                0
        );
        follower.manual(powers);

        follower.update();
        telemetry.addData("Pose", Math.toDegrees(follower.pose().heading()));

        if (gamepad1.back) {
            schedule(new SequentialCommandGroup(
                    Init(intake),
                    new InstantCommand(() -> intake_flage = 0)
            ));
        }

        if (gamepad1.left_bumper && !left_bumper_Prev) {
            schedule(new SequentialCommandGroup(
                    intakeFront(intake),
                    new InstantCommand(() -> intake_flage = 1)
            ));

        }
        left_bumper_Prev = gamepad1.left_bumper;

        if (!robot.intakeBeam1.getState() && intake_flage == 1) {
            schedule(new SequentialCommandGroup(
                    feederStop(intake),
                    ShooterSlow(intake),
                    new InstantCommand(() -> intake_flage = 2)
            ));

        }

        if (intake_flage == 2) {
            schedule(
                    new WaitForSensorCommand(() -> !robot.intakeBeam2.getState(), 300).andThen(
//            );
//            schedule(
                            new SequentialCommandGroup(
                                    new InstantCommand(() -> intake_flage = 3)
                            )
                    )
            );
//            intake_flage = 3;
        }

        if (!robot.intakeBeam2.getState() && intake_flage == 3) {
            schedule(new SequentialCommandGroup(
//                    intakeFrontSlow(intake),
                    new InstantCommand(() -> intake_flage = 4)
            ));

        }

//        if (!robot.intakeBeam3.getState() && intake_flage == 4) {
//            schedule(new SequentialCommandGroup(
//                    new ParallelCommandGroup(
//                            Shooter(intake),
//                            intakeStop(intake)
//                    ),
//                    feederReverse(intake),
//                    new WaitCommand(5),
//                    feederStop(intake)
//            ));
//            intake_flage = 5;
//        }

//        if (intake_flage == 4) {
//            schedule(
//                    new WaitForSensorCommand(() -> !robot.intakeBeam3.getState(), 0).andThen(
//                            new SequentialCommandGroup(
//                                    new InstantCommand(()-> intake_flage = 5),
//                                    new ParallelCommandGroup(
//                                            Shooter(intake),
//                                            intakeStop(intake)
//                                    ),
//                                    feederReverse(intake),
////                                    new WaitCommand(2),
//                                    feederStop(intake)
//                            )
//                    )
//            );
//
//        }


        if (intake_flage == 4 && !robot.intakeBeam3.getState()) {
            schedule(
                    new SequentialCommandGroup(
                            new WaitCommand(500),
                            new ParallelCommandGroup(
                                    Shooter(intake),
                                    intakeStop(intake)
                            ),
                            feederReverse(intake),
                            new WaitCommand(2),
                            feederStop(intake),
                            new InstantCommand(() -> intake_flage = 5)
                    )
            );
        }

        if (gamepad1.right_trigger > 0.5 && !right_trigger_Prev && robot.shooter1.getVelocity() > 500) {
            schedule(new SequentialCommandGroup(
                    new InstantCommand(() -> robot.feeder.setPower(-1)),
                    feed(intake)
            ));
            intake_flage = 0;

            schedule(
                    new WaitForSensorCommand(() -> (robot.intakeBeam2.getState() && robot.intakeBeam2.getState() && robot.intakeBeam2.getState()), 500).andThen(
//            );
//            schedule(
                            new SequentialCommandGroup(
                                    ShooterStop(intake),
                                    intakeStop(intake),
                                    feederStop(intake)
                            )
                    )
            );
        }
        right_trigger_Prev = gamepad1.right_trigger > 0.5;


        if (gamepad1.a){
            schedule(
                    new SequentialCommandGroup(
                            FlowerPollenInput(intake)
                    ));
        }
        if (gamepad1.y){
            schedule(
                    new SequentialCommandGroup(
                            FlowerPollenStop(intake)
                    ));
        }


        if (gamepad1.dpad_down && !dpad_down_Prev) {
            schedule(new SequentialCommandGroup(
                    intakeReverse(intake),
                    new WaitCommand(500),
                    intakeStop(intake),
                    feederStop(intake)
            ));
            intake_flage = 0;
        }
        dpad_down_Prev = gamepad1.dpad_down;


//        Globals.GetMotorVal1 = robot.shooter1.getVelocity();
//        Globals.GetMotorVal2 = robot.shooter2.getVelocity();
//        Globals.voltage = robot.voltageSensor.getVoltage();
        telemetry.addData("hi", intake_flage);
//        telemetry.addData("front beam", robot.intakeBeam1.getState());
//        telemetry.addData("mid beam", robot.intakeBeam2.getState());
        telemetry.addData("back beam", robot.intakeBeam3.getState());

        telemetry.addData("Shooter1 ", robot.shooter1.getVelocity());
        telemetry.addData("Shooter2 ", robot.shooter2.getVelocity());
        telemetry.addData("target ", Globals.SH_FAST);
        telemetry.addData("loop time", looptime.milliseconds());

//        telemetry.addLine("Intake | Pos: " + robot.intake.getCurrentPosition()
//                + " | Vel: " + robot.intake.getVelocity()
//                + " | Curr: " + robot.intake.getCurrent(CurrentUnit.AMPS));
//        telemetry.addLine("Feeder | Pos: " + robot.feeder.getCurrentPosition()
//                + " | Vel: " + robot.feeder.getVelocity()
//                + " | Curr: " + robot.feeder.getCurrent(CurrentUnit.AMPS));
//        telemetry.addLine("Shooter1 | Pos: " + robot.shooter1.getCurrentPosition()
//                + " | Vel: " + robot.shooter1.getVelocity()
//                + " | Curr: " + robot.shooter1.getCurrent(CurrentUnit.AMPS));
//        telemetry.addLine("Shooter2 | Pos: " + robot.shooter2.getCurrentPosition()
//                + " | Vel: " + robot.shooter2.getVelocity()
//                + " | Curr: " + robot.shooter2.getCurrent(CurrentUnit.AMPS));
        telemetry.update();


    }
}
