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
import com.acmerobotics.dashboard.config.Config;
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
import org.firstinspires.ftc.teamcode.turrettracking.PoseSource;
import org.firstinspires.ftc.teamcode.turrettracking.TurretTracker;

import java.util.List;

/**
 * Tele_V6 with turret tracking from the turrettracking package (TurretTracker on this
 * TeleOp's own follower, navX heading). Everything else is the same as Tele_V6.
 *
 * Field quadrants (center = CENTER_X, CENTER_Y = 72, 72):
 *   part 1 = top-right (BLUE)    part 2 = top-left (RED)
 *   part 3 = bottom-left (RED)   part 4 = bottom-right (BLUE)
 * Each quadrant has its own turret trim (TRIM_Q1..TRIM_Q4, tune on the Dashboard).
 * The dpad trim (driverTrim) is added on top of the quadrant trim.
 *
 * Turret controls:
 *   init         gamepad1 LB = RED, RB = BLUE (robot on that alliance's start spot)
 *   gamepad1 y            turret tracking on / off
 *   gamepad1 x            FULL RESET on the start spot: pose, turret to center, turret + flywheel trims to 0
 *   gamepad1 b / back     BLUE / RED (same as Tele_V6)
 *   gamepad1 dpad L / R   turret trim 1 deg left / right (on top of the quadrant trim)
 *   gamepad1 dpad_up      driver trim back to 0
 *   gamepad2 dpad U / D   flywheel trim +/- FLYWHEEL_TRIM_STEP (added to Globals.SH_FAST / SH_SLOW)
 * Goal 1 / goal 2 is picked from robot y (switch at SWITCH_Y = 72).
 */
@Config
@TeleOp
public class Tele_V8_Turret extends CommandOpMode {

    public boolean left_bumper_Prev = false;
    public boolean right_trigger_Prev = false;
    public boolean dpad_down_Prev = false;

    ElapsedTime looptime = new ElapsedTime();

    public int intake_flage = 0;
    IntakeSubsystem intake;
//    public Pose startPose = new Pose(0, 0, 0);
    public static Follower follower;
    private final RobotHardware robot = RobotHardware.getInstance();
    public List<LynxModule> allHubs;

    FtcDashboard dashboard;

    TurretTracker turret;
    boolean pUp, pL, pR, pY, pX, pU2, pD2;

    // goal 1 (NEAR) below SWITCH_Y, goal 2 (FAR) above, with hysteresis so it can't flicker
    public static double SWITCH_Y = 72, SWITCH_HYST = 3;

    // ---- per-quadrant turret trim (degrees) ----
    // part 3 (bottom-left, includes 0,0) is the reference, so it stays 0.
    // Tune the others from the FTC Dashboard.
    public static double CENTER_X = 72, CENTER_Y = 72;
    public static double TRIM_Q1 = 0, TRIM_Q2 = 0, TRIM_Q3 = 0, TRIM_Q4 = 0;
    double driverTrim = 0;   // dpad trim, added on top of the quadrant trim
    int quadrant = 3;

    // start corner chosen in init (side comes from the alliance, top/bottom from the dpad)
    public static double FIELD_MAX = 144;   // set 141.5 if your Pose coordinates use the 141.5 field
    boolean startTop = false;

    // driver flywheel trim
    public static double FLYWHEEL_TRIM_STEP = 20;
    double flywheelTrim = 0;
    // last shooter velocity this TeleOp wrote, so it only re-writes when the state or trim changes
    IntakeSubsystem.ShootState lastShState = null;
    double lastFlywheelTrim = 0;


    @Override
    public void initialize() {

        allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        CommandScheduler.getInstance().reset();
        robot.init(hardwareMap);
        follower = Constants.create(hardwareMap);

        intake = new IntakeSubsystem(robot, hardwareMap);

        dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // turret tracking on THIS follower (follower.update() below keeps the pose fresh)
        turret = new TurretTracker(hardwareMap, PoseSource.fromFollower(follower));
        TurretTracker.trimDeg = 0;   // statics survive between OpModes - start every match with no trim
        driverTrim = 0;

        // start pose: Auto's last pose if an Auto saved one, else the alliance start spot
        boolean fromAuto = turret.useAutoPose();
        while (opModeInInit()) {
            if (gamepad1.left_bumper) TurretTracker.alliance = TurretTracker.Alliance.RED;
            if (gamepad1.right_bumper) TurretTracker.alliance = TurretTracker.Alliance.BLUE;
            if (gamepad1.dpad_down) startTop = false;   // bottom corner (y = 0)
            if (gamepad1.dpad_up) startTop = true;      // top corner (y = FIELD_MAX)
            quadrant = startQuadrant();
            telemetry.addData("Alliance (LB red / RB blue)", TurretTracker.alliance);
            telemetry.addData("Start corner (dpad down = bottom / up = top)", startTop ? "TOP" : "BOTTOM");
            telemetry.addData("Start quadrant", quadrant);
            telemetry.addData("Pose", fromAuto ? "from Auto" : "start corner - put the robot on it");
            telemetry.update();
        }
        if (!fromAuto) {
            turret.resetToStart();
            follower.setPose(startCornerPose());   // start directly in the chosen quadrant
        }

//        schedule(new SequentialCommandGroup(
//                Init(intake),
//                new InstantCommand(() -> robot.turret1.setPosition(0.39)),
//                new InstantCommand(() -> robot.turret2.setPosition(0.39))
////                new InstantCommand(()-> robot.turret1.setPosition(0.3)),
////                new InstantCommand(()-> robot.turret2.setPosition(0.3))
//        ));

    }

    @Override
    public void run() {
        looptime.reset();

        intake.updatePIDF();

        CommandScheduler.getInstance().run(); // also runs turret.periodic() (tracking)
        applyFlywheelTrim();

        for (LynxModule hub : allHubs) {
            hub.clearBulkCache();
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x * 0.7,
                0
//                    follower.pose().heading()
        );
        follower.manual(powers);
        follower.update();

        Pose p = follower.pose();
        selectGoal(p.y());


        if (gamepad1.y && !pY) turret.setEnabled(!turret.isEnabled());
        if (gamepad1.dpad_left && !pL) driverTrim += 1;
        if (gamepad1.dpad_right && !pR) driverTrim -= 1;
        if (gamepad1.dpad_up && !pUp) driverTrim = 0;
        if (gamepad2.dpad_up && !pU2) flywheelTrim += FLYWHEEL_TRIM_STEP;
        if (gamepad2.dpad_down && !pD2) flywheelTrim -= FLYWHEEL_TRIM_STEP;
        if (gamepad1.x && !pX) fullReset();
        pUp = gamepad1.dpad_up; pL = gamepad1.dpad_left; pR = gamepad1.dpad_right; pY = gamepad1.y;
        pX = gamepad1.x; pU2 = gamepad2.dpad_up; pD2 = gamepad2.dpad_down;

        // quadrant trim + driver trim -> the trim TurretTracker uses
        quadrant = quadrantOf(p);
        double quadTrim = (quadrant == 1) ? TRIM_Q1
                : (quadrant == 2) ? TRIM_Q2
                  : (quadrant == 3) ? TRIM_Q3 : TRIM_Q4;
        TurretTracker.trimDeg = driverTrim + quadTrim;


        turret.addTelemetry(telemetry);
        telemetry.addData("Quadrant", quadrant);
        telemetry.addData("driverTrim", driverTrim);
        telemetry.addData("quadTrim", quadTrim);
        telemetry.addData("Trims turret / fly", "%.0f deg / %.0f", TurretTracker.trimDeg, flywheelTrim);
        telemetry.addData("Can shoot", turret.canShoot());
        telemetry.addData("turret1 Pose", robot.turret1.getPosition());
        telemetry.addData("turret2 Pose", robot.turret2.getPosition());

        //TODO reset heading
        boolean red = TurretTracker.alliance == TurretTracker.Alliance.RED;
        double rx = red ? 0 : 144;
        double rh = red ? 0 : Math.PI;
        if (gamepad1.left_stick_button)  follower.setPose(new Pose(rx, red ? 144 : 0, rh));
        if (gamepad1.right_stick_button) follower.setPose(new Pose(rx, red ? 0 : 144, rh));


        if (gamepad1.b) {
            TurretTracker.alliance = TurretTracker.Alliance.BLUE;
        }

        if (gamepad1.back) {
            schedule(new SequentialCommandGroup(
                    Init(intake),
                    new InstantCommand(() -> TurretTracker.alliance = TurretTracker.Alliance.RED),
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
                            new SequentialCommandGroup(
                                    new InstantCommand(() -> intake_flage = 3)
                            )
                    )
            );
        }

        if (!robot.intakeBeam2.getState() && intake_flage == 3) {
            schedule(new SequentialCommandGroup(
                    new InstantCommand(() -> intake_flage = 4)
            ));

        }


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
                            new SequentialCommandGroup(
                                    ShooterStop(intake),
                                    intakeStop(intake),
                                    feederStop(intake)
                            )
                    )
            );
        }
        right_trigger_Prev = gamepad1.right_trigger > 0.5;


        if (gamepad2.a){
            schedule(
                    new SequentialCommandGroup(
                            FlowerPollenInput(intake)
                    ));
        }
        if (gamepad2.y){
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


        telemetry.addData("hi", intake_flage);
        telemetry.addData("back beam", robot.intakeBeam3.getState());

        telemetry.addData("Shooter1 ", robot.shooter1.getVelocity());
        telemetry.addData("Shooter2 ", robot.shooter2.getVelocity());
        telemetry.addData("target ", Globals.SH_FAST + flywheelTrim);
        telemetry.addData("loop time", looptime.milliseconds());
        telemetry.update();

    }

    /** Quadrant of the chosen start corner: RED = 3 (bottom) / 2 (top), BLUE = 4 (bottom) / 1 (top). */
    private int startQuadrant() {
        boolean red = TurretTracker.alliance == TurretTracker.Alliance.RED;
        if (red) return startTop ? 2 : 3;
        return startTop ? 1 : 4;
    }

    /** Start pose in the chosen corner (same x / heading convention as the stick-button resets). */
    private Pose startCornerPose() {
        boolean red = TurretTracker.alliance == TurretTracker.Alliance.RED;
        double x = red ? 0 : FIELD_MAX;
        double y = startTop ? FIELD_MAX : 0;
        double h = red ? 0 : Math.PI;
        return new Pose(x, y, h);
    }

    /** Field quadrant of the robot: 1 top-right, 2 top-left, 3 bottom-left, 4 bottom-right. */
    private int quadrantOf(Pose p) {
        boolean right = p.x() > CENTER_X;
        boolean top   = p.y() > CENTER_Y;
        if (right && top)   return 1;
        if (!right && top)  return 2;
        if (!right && !top) return 3;
        return 4;
    }

    /** Goal 1 (NEAR) when the robot is below SWITCH_Y, goal 2 (FAR) above. */
    private void selectGoal(double y) {
        if (TurretTracker.upCell == TurretTracker.Cell.NEAR && y > SWITCH_Y + SWITCH_HYST) {
            TurretTracker.upCell = TurretTracker.Cell.FAR;
        } else if (TurretTracker.upCell == TurretTracker.Cell.FAR && y < SWITCH_Y - SWITCH_HYST) {
            TurretTracker.upCell = TurretTracker.Cell.NEAR;
        }
    }

    /** Robot on the start spot: pose, turret and all trims back to a known state. */
    private void fullReset() {
        turret.resetToStart();
        follower.setPose(startCornerPose());
        driverTrim = 0;
        TurretTracker.trimDeg = 0;
        flywheelTrim = 0;
    }

    /**
     * Flywheel trim on top of EDUCO's fixed speeds. IntakeSubsystem writes Globals.SH_FAST / SH_SLOW when the
     * shooter state changes; right after that (and whenever the trim changes) this re-writes the velocity
     * with the trim added. INIT / MIN (stopped) are never trimmed.
     */
    private void applyFlywheelTrim() {
        IntakeSubsystem.ShootState s = intake.ShState;
        if (s == lastShState && flywheelTrim == lastFlywheelTrim) return;
        lastShState = s;
        lastFlywheelTrim = flywheelTrim;
        double base;
        if (s == IntakeSubsystem.ShootState.FAST) base = Globals.SH_FAST;
        else if (s == IntakeSubsystem.ShootState.SLOW) base = Globals.SH_SLOW;
        else return;
        robot.shooter1.setVelocity(base + flywheelTrim);
        robot.shooter2.setVelocity(base + flywheelTrim);
    }
}
