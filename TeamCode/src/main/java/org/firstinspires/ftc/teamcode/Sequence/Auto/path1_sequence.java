package org.firstinspires.ftc.teamcode.Sequence.Auto;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.pedropathing.follower.Follower;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystem.WaitForSensorCommand;

public class path1_sequence {

    public static final RobotHardware robot = RobotHardware.getInstance();
    public Follower follower;

    public static Command Intake(IntakeSubsystem intake){

        return new SequentialCommandGroup(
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


    public static Command shoot (IntakeSubsystem intake){
            return new SequentialCommandGroup(
                    intake.Stopper(IntakeSubsystem.StopperState.INIT),
                    intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST),
                    intake.PollenIntake(IntakeSubsystem.IntakePollenState.FAST),
                    new WaitForSensorCommand(()-> robot.intakeBeam2.getState() && robot.intakeBeam2.getState() && robot.intakeBeam2.getState(), 1000).andThen(
                            intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT),
                            intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT)
                    )
            );
    }

}
