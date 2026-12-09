package org.firstinspires.ftc.teamcode.Sequence;

import com.arcrobotics.ftclib.command.Command;
import com.arcrobotics.ftclib.command.ParallelCommandGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;

public class test {
    private final RobotHardware robot = RobotHardware.getInstance();

    public static Command Init(IntakeSubsystem intake){

        return new ParallelCommandGroup(
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT),
                intake.Stopper(IntakeSubsystem.StopperState.INIT),
                intake.FlowerPollen(IntakeSubsystem.FlowerPollen.INIT),
                intake.Shooter(IntakeSubsystem.ShootState.INIT)
        );

    }
    public static Command intakeFront(IntakeSubsystem intake){

        return new SequentialCommandGroup(

                intake.Stopper(IntakeSubsystem.StopperState.INIT),
                new WaitCommand(250),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.FAST),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST)
        );

    }

    public static Command intakeFrontSlow(IntakeSubsystem intake){

        return new ParallelCommandGroup(

                intake.Stopper(IntakeSubsystem.StopperState.INIT),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.SLOW)
//                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.SLOW)

        );

    }

    public static Command feed(IntakeSubsystem intake){

        return new SequentialCommandGroup(


//                intake.PollenFeeder(IntakeSubsystem.F eederPollenState.REVERSE),
//                new WaitCommand(500),
                intake.Stopper(IntakeSubsystem.StopperState.FULL),
                intake.FlowerPollen(IntakeSubsystem.FlowerPollen.INIT),
                new WaitCommand(150),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.FAST)

        );

    }

    public static Command feederStop(IntakeSubsystem intake){

        return new ParallelCommandGroup(
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT)
        );

    }
    public static Command feederReverse(IntakeSubsystem intake){

        return new ParallelCommandGroup(
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.REVERSE)
        );

    }

    public static Command intakeStop(IntakeSubsystem intake){

        return new ParallelCommandGroup(

                intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT),
//                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT),
                intake.Stopper(IntakeSubsystem.StopperState.FULL)
//                intake.FlowerPollen(IntakeSubsystem.FlowerPollen.INIT)

        );

    }

    public static Command intakeReverse(IntakeSubsystem intake){

        return new ParallelCommandGroup(

                intake.PollenIntake(IntakeSubsystem.IntakePollenState.REVERSE),
                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.REVERSE),
                intake.Stopper(IntakeSubsystem.StopperState.INIT)

        );

    }

    public static Command Shooter(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.Shooter(IntakeSubsystem.ShootState.FAST),
                intake.Hood(IntakeSubsystem.HoodState.FAST)

        );
    }

    public static Command ShooterSlow(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.Shooter(IntakeSubsystem.ShootState.SLOW),
                intake.Hood(IntakeSubsystem.HoodState.FAST)

        );
    }

    public static Command ShooterStop(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.Shooter(IntakeSubsystem.ShootState.INIT),
                intake.Hood(IntakeSubsystem.HoodState.FAST)

        );
    }

    public static Command FlowerPollenInput(IntakeSubsystem intake){
        return new SequentialCommandGroup(

                intake.FlowerPollen(IntakeSubsystem.FlowerPollen.LOW)

        );
    }

    public static Command FlowerPollenStop(IntakeSubsystem intake){
        return new SequentialCommandGroup(

                intake.FlowerPollen(IntakeSubsystem.FlowerPollen.INIT)

        );
    }

    public static Command IntakeForFlower(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.FAST),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.REVERSE),
                intake.FlowerIntake(IntakeSubsystem.FlowerRampState.FAST),
                intake.FlowerFeed(IntakeSubsystem.FlowerState.INIT)

        );
    }


    public static Command FLowerSLiderHigh(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.PollenFeeder(IntakeSubsystem.FeederPollenState.INIT),
                intake.PollenIntake(IntakeSubsystem.IntakePollenState.INIT),
                intake.FlowerIntake(IntakeSubsystem.FlowerRampState.SLOW),
                intake.FlowerFeed(IntakeSubsystem.FlowerState.INIT),
                intake.Slider(IntakeSubsystem.RampState.HIGH)

        );
    }

    public static Command FLowerFeeder(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.FlowerIntake(IntakeSubsystem.FlowerRampState.FAST),
                intake.FlowerFeed(IntakeSubsystem.FlowerState.FEED),
                intake.Slider(IntakeSubsystem.RampState.HIGH)

        );
    }

    public static Command FLowerSLiderLow(IntakeSubsystem intake){
        return new ParallelCommandGroup(

                intake.FlowerIntake(IntakeSubsystem.FlowerRampState.STOP),
                intake.FlowerFeed(IntakeSubsystem.FlowerState.INIT),
                intake.Slider(IntakeSubsystem.RampState.INIT)

        );
    }
}
