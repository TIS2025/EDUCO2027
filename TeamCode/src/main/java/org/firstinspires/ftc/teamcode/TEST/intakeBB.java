package org.firstinspires.ftc.teamcode.TEST;

import com.arcrobotics.ftclib.command.CommandOpMode;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.Hardware.RobotHardware;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp
public class intakeBB extends CommandOpMode {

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

    public Pose startPose = new Pose(72, 0, 0);
    public static Follower follower;



    private final RobotHardware robot = RobotHardware.getInstance();

    @Override
    public void initialize() {
        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);

    }

    @Override
    public void run(){
        brokenSinceNs = clearSinceNs = System.nanoTime();

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                   - gamepad1.left_stick_x*1.25,
                   - gamepad1.right_stick_x,
                    0
//                    follower.pose().heading()
            );
            follower.manual(powers);
//        follower.manual(
//                -gamepad1.left_stick_y,
//                gamepad1.left_stick_x,
//                gamepad1.right_stick_x
//        );

            follower.update();

            boolean reversing = gamepad1.x;

            // ---------- Beam break count (once per loop) ----------
            updateBeamCount(reversing);

            boolean feederFull = pollenCount >= 1;
            boolean full = pollenCount >= 3;

            // ---------- Controls ----------
            if (gamepad1.a && !aPrev) intakeOn = !intakeOn;
            if (gamepad1.b && !bPrev) feederOn = !feederOn;
            aPrev = gamepad1.a;
            bPrev = gamepad1.b;

            if (gamepad1.y) {
                intakeOn = false;
                feederOn = false;
            }

            if (gamepad1.left_bumper) {
                pollenCount = 0;
                armed = true;
                feederFull = false;
                full = false;
            }

            if (feederFull) feederOn = false;                 // feeder locked at FEEDER_STOP_COUNT
            if (full) { intakeOn = false; feederOn = false; } // both locked at MAX_POLLEN

            // ---------- Motors ----------
            if (reversing) {
                robot.intake.setPower(-0.5);
                robot.feeder.setPower(-0.5);
            } else {
                robot.intake.setPower(intakeOn ? 0.8 : 0);
                robot.feeder.setPower(feederOn ? 1 : 0);
            }

            if(gamepad1.dpad_left){
                robot.intake.setPower(1);
                robot.feeder.setPower(1);
            }

            // ---------- Telemetry ----------
            telemetry.addData("POLLEN COUNT", "%d / %d%s", pollenCount, MAX_POLLEN,
                    full ? "  FULL - LB to reset" : feederFull ? "  feeder stopped" : "");
            telemetry.addData("B1", beamPrev ? "BROKEN" : "clear");
            telemetry.addData("RF", robot.intake.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("RB", robot.feeder.getCurrent(CurrentUnit.AMPS));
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
