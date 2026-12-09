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
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.command.WaitCommand;
//import com.google.firebase.crashlytics.buildtools.reloc.org.apache.http.client.methods.Configurable;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.pedropathing.tuning.Configurable;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystem.IntakeSubsystem;

@TeleOp
public class simple_tele2 extends CommandOpMode {
    boolean feederFull = false;
    boolean full = false;
    private static final double MIN_CLEAR_MS = 25 ;
    private static final double MIN_BREAK_MS = 10;
    private static final boolean B1_BROKEN_WHEN_LOW = true;
    private static final int MAX_POLLEN = 4;
    private boolean intakeOn = false;
    private boolean feederOn = false;
    private boolean aPrev = false;
    private boolean bPrev = false;

    // beam break counting state
    private int pollenCount = 0;
    private boolean armed = true;        // true = ready to count the next pollen
    private boolean beamPrev = false;
    private long brokenSinceNs = 0;
    private long clearSinceNs = 0;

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
                - gamepad1.left_stick_x,
                - gamepad1.right_stick_x*0.7,
                0
//                    follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        boolean reversing = gamepad1.dpad_left;

        if (gamepad1.left_bumper){
            schedule(new SequentialCommandGroup(
                    intakeFront(intake),
                    new InstantCommand(()-> intakeOn = true),
                    new InstantCommand(()-> feederOn = true)
            ));
        }

        if (reversing){
            schedule(new SequentialCommandGroup(
                    intakeReverse(intake)
            ));
        }

        updateBeamCount(reversing);

        feederFull = pollenCount >= 1;
        full = pollenCount >= 3;

        if (gamepad1.back) {
            pollenCount = 0;
            armed = true;
            feederFull = false;
            full = false;
        }

        if (feederFull) feederOn = false;                 // feeder locked at FEEDER_STOP_COUNT
        if (full) { intakeOn = false; feederOn = false; } // both locked at MAX_POLLEN

        if (reversing) {
            robot.intake.setPower(-0.5);
            robot.feeder.setPower(-0.5);
        } else {
            robot.intake.setPower(intakeOn ? 0.8 : 0);
            robot.feeder.setPower(feederOn ? 1 : 0);
        }


        if (gamepad1.dpad_down){
            schedule(new SequentialCommandGroup(
                    intakeStop(intake),
                    new InstantCommand(()-> intakeOn = false),
                    new InstantCommand(()-> feederOn = false)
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
                    new WaitCommand(500),
                    intakeStop(intake),
                    new InstantCommand(()-> feederFull = false),
                    new InstantCommand(()-> pollenCount = 0),
                    new InstantCommand(()-> full = false),
                    new InstantCommand(()-> armed = false)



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

        telemetry.addData("POLLEN COUNT", "%d / %d%s", pollenCount, MAX_POLLEN,
                full ? "  FULL - LB to reset" : feederFull ? "  feeder stopped" : "");
        telemetry.addData("B1", beamPrev ? "BROKEN" : "clear");

        telemetry.addData("hi", intakeOn);
        telemetry.addData("hi", feederOn);
        telemetry.update();


    }

    private void updateBeamCount(boolean reversing) {
        boolean broken = B1_BROKEN_WHEN_LOW != robot.intakeBeam2.getState();
        long now = System.nanoTime();

        if (broken && !beamPrev) brokenSinceNs = now;  // beam just broke
        if (!broken && beamPrev) clearSinceNs = now;   // beam just cleared

        if (broken) {
            double brokenMs = (now - brokenSinceNs) / 1e6;
            if (armed && brokenMs >= MIN_BREAK_MS) {
                armed = false;                          // don't count this pollen again
                if (!reversing) {
                    pollenCount++;
                    gamepad1.rumble(100);
                }
            }
        } else {
            double clearMs = (now - clearSinceNs) / 1e6;
            if (clearMs >= MIN_CLEAR_MS) armed = true;  // pollen fully passed, ready for next
        }

        beamPrev = broken;
    }
}
