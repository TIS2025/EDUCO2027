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

import org.firstinspires.ftc.teamcode.Hardware.Globals;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.Path.PathTest1;
import org.firstinspires.ftc.teamcode.driveCommand.PathCommand;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.WaitForSensorCommand;

@Autonomous
public class testFull extends LinearOpMode {

    private final RobotHardware robot = RobotHardware.getInstance();
    IntakeSubsystem intake;
    public static Follower follower;

    private ElapsedTime endTimer = new ElapsedTime();
    public static boolean endTrajectory = true;
    private PathTest1 path1; // Paths defined in the Paths class


    @Override
    public void runOpMode() throws InterruptedException {

        robot.init(hardwareMap);

        intake = new IntakeSubsystem(robot);

        follower = Constants.create(hardwareMap);
        path1 = new PathTest1(); // Initialize paths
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
                        new InstantCommand(()-> Globals.SH_FAST = 1930),
                        new InstantCommand(()-> robot.turret1.setPosition(0.17)),
                        new InstantCommand(()-> robot.turret2.setPosition(0.17)),
                        new InstantCommand(()-> robot.deployable.setPosition(0.05)),
                        new WaitCommand(2000),
                        Shoot(),
                        new WaitCommand(500)
                ),

                new PathCommand(follower, path1.GARDEN ).andThen(
                        new InstantCommand(()-> robot.intake.setPower(0.8))
                ),

                new PathCommand(follower, path1.PATH2,0.5, 1.5).alongWith(
                        Intake()
                ),


                new SequentialCommandGroup(
                        new InstantCommand(()-> robot.intake.setPower(0.8)),
                        new InstantCommand(()-> robot.turret1.setPosition(0.28)),
                        new InstantCommand(()-> robot.turret2.setPosition(0.28))
                ),


                new PathCommand(follower, path1.SHOOT2 ).andThen(
                        new InstantCommand(()-> Globals.SH_FAST = 1960),
                        new InstantCommand(()-> robot.intake.setPower(0)),
                        new WaitCommand(600),
                        Shoot(),
                        new InstantCommand(()-> robot.deployable.setPosition(0.59))
                ),

                new PathCommand(follower, path1.FLOWER1).andThen(
                        new WaitCommand(4000)
                ),

                new PathCommand(follower, path1.SHOOT3),

                new PathCommand(follower, path1.FLOWER2),

                new PathCommand(follower, path1.SHOOT4),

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

                new WaitForSensorCommand(()-> robot.intakeBeam2.getState() && robot.intakeBeam2.getState() && robot.intakeBeam2.getState(), 1400,1000).andThen(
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
                new WaitForSensorCommand(()-> !robot.intakeBeam1.getState(),400,1).andThen(
                        new SequentialCommandGroup(

                                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT)

                        )
                ),
                new WaitForSensorCommand(()-> !robot.intakeBeam3.getState(),800,500).andThen(
                        new SequentialCommandGroup(

                                intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT),
                                intake.Stopper(IntakeSubsystem.StopperState.INIT)

                        )
                )

        );
    }
}
