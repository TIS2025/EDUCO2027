package org.firstinspires.ftc.teamcode.Auto;

import static org.firstinspires.ftc.teamcode.Sequence.test.Shooter;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.Path.PathTest;
import org.firstinspires.ftc.teamcode.driveCommand.PathCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.WaitForSensorCommand;

@Autonomous
public class test1Auto extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    IntakeSubsystem intake;
    public static Follower follower;

    private ElapsedTime endTimer = new ElapsedTime();
    public static boolean endTrajectory = true;
    private PathTest path1; // Paths defined in the Paths class


    @Override
    public void runOpMode() throws InterruptedException {

        robot.init(hardwareMap);

        intake = new IntakeSubsystem(robot);

        follower = Constants.create(hardwareMap);
        path1 = new PathTest(); // Initialize paths
        follower.setPose(path1.startPose);


        while (opModeInInit()) {
            CommandScheduler.getInstance().reset();
            telemetry.addLine("Ready");
            telemetry.update();
        }

        waitForStart();

        SequentialCommandGroup path = new SequentialCommandGroup(
//                Shoot(),   // already at the shoot spot, so shoot first
                new SequentialCommandGroup(
                        Shooter(intake),
                        new InstantCommand(()-> robot.turret1.setPosition(0)),
                        new InstantCommand(()-> robot.turret2.setPosition(0)),
                        new WaitCommand(500),
                        Shoot(),
                        new WaitCommand(1000)
                ),

                new PathCommand(follower, path1.PATH1 ),
//                        .deadlineWith(
//                        Intake()
//                ),


                new PathCommand(follower, path1.GARDEN_INTAKE,0.5,5).deadlineWith(

                        new InstantCommand(()-> robot.turret1.setPosition(0.65)),
                        new InstantCommand(()-> robot.turret2.setPosition(0.65))

                ),

                new SequentialCommandGroup(
                new WaitCommand(1000)
                ),


                new PathCommand(follower, path1.SHOOT2 ).andThen(
                        new WaitCommand(500),
                        Shoot()
                ),
                new SequentialCommandGroup(
                        new WaitCommand(1000)
                ),
                new PathCommand(follower, path1.PARK )
        );


        if (isStopRequested()) return;

        CommandScheduler.getInstance().schedule(path);

        while (opModeIsActive()) {




            CommandScheduler.getInstance().run();
            follower.update();
//            Pose pose = follower.pose();

        }
    }


    public Command Shoot(){
        return new SequentialCommandGroup(
                intake.Stopper(IntakeSubsystem.StopperState.FULL),
                new WaitCommand(250),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.FAST),

                new WaitForSensorCommand(()-> robot.intakeBeam2.getState() && robot.intakeBeam2.getState() && robot.intakeBeam2.getState(), 1000).andThen(
                        intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT),
                        intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT)
                )
        );
    }

    public Command Intake(){
        return new SequentialCommandGroup(
                intake.Stopper(IntakeSubsystem.StopperState.INIT),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.FAST),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST),
                new WaitForSensorCommand(()-> !robot.intakeBeam1.getState()).andThen(
                        new SequentialCommandGroup(

                                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT)

                        )
                ),
                new WaitForSensorCommand(()-> !robot.intakeBeam3.getState(),500).andThen(
                        new SequentialCommandGroup(

                                intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT),
                                intake.Stopper(IntakeSubsystem.StopperState.INIT)

                        )
                )

        );
    }
}
