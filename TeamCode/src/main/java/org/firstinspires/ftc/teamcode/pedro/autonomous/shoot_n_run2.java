
package org.firstinspires.ftc.teamcode.pedro.autonomous;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ServoSubsystem;

@Autonomous(name = "RedBackParkAuto2", group = "Auto")

public class shoot_n_run2 extends LinearOpMode {

    // =========================================
    // MECHANISM CONSTANTS
    // =========================================

    private static final double OPEN_FLOWER = 0.6;
    private static final double CLOSED_FLOWER = 0.19;

    private static final double STOPPER_OPEN = 0.6;
    private static final double STOPPER_CLOSED = 0.1;

    private static final int DEFAULT_RPM = 3250;

    private static final double INTAKE_POWER = 0.9;

    private static final double BALL_BATCH_TIME = 0.85;
    private static final double BETWEEN_BATCH_DELAY = 0.3;

    private static final double SPINUP_TIMEOUT = 3.0;

    // =========================================
    // HARDWARE
    // =========================================

    private Follower follower;

    private DriveSubsystem drive;
    private OuttakeSubsystem outtake;
    private IntakeSubsystem intake;
    private ServoSubsystem servo;

    // =========================================
    // TIMERS
    // =========================================

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // =========================================
    // CONTROL FLAGS
    // =========================================

    private boolean pathStarted = false;
    private boolean pathWasBusy = false;

    private boolean outtakeStarted = false;

    private boolean spinupTimedOut = false;

    // 0 = waiting for RPM
    // 1 = first batch
    // 2 = recovery pause
    // 3 = final batch

    private int feedPhase = 0;

    // =========================================
    // STATE MACHINE
    // =========================================

    public enum PathState {

        INITIAL_OUTTAKE,

        MOVE_TO_FINISH,

        FINISHED
    }

    private PathState statePath = PathState.INITIAL_OUTTAKE;

    // =========================================
    // FIELD POSITIONS
    // =========================================


    private final Pose start = poseFactory.of(61.4841, 135.6251, 270);
    private final Pose point1 = poseFactory.of(6.4132, 116.6594, 0);
    private final Pose point1Control1 = poseFactory.of(61.7493, 99.312, 0);




    // =========================================
    // MAIN
    // =========================================

    @Override
    public void runOpMode() {

        telemetry.addData("Status", "Initializing");
        telemetry.update();

        initializeHardware();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            stopAllMechanisms();
            return;
        }

        while (opModeIsActive()) {

            follower.update();

            Scheduler.execute();

            updateStateMachine();

            displayTelemetry();
        }

        stopAllMechanisms();
    }

    // =========================================
    // HARDWARE INITIALIZATION
    // =========================================

    private void initializeHardware() {

        outtake = new OuttakeSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        servo = new ServoSubsystem(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);

        outtake.setPIDF(
                OuttakeSubsystem.DEFAULT_P,
                OuttakeSubsystem.DEFAULT_I,
                OuttakeSubsystem.DEFAULT_D,
                OuttakeSubsystem.DEFAULT_F
        );

        outtake.setVelocityRPM(0);

        intake.setPower(0);

        servo.setServoPosition(STOPPER_CLOSED);
        servo.setServoflowerPosition(OPEN_FLOWER);

        follower = Constants.create(hardwareMap);

        follower.setPose(start);
        follower.update();
    }

    // =========================================
    // STATE MACHINE
    // =========================================

    private void updateStateMachine() {

        switch (statePath) {

            // ---------------------------------
            // SHOOT PRELOADED BALLS
            // ---------------------------------

            case INITIAL_OUTTAKE:

                runOuttake(PathState.MOVE_TO_FINISH);

                break;

            // ---------------------------------
            // PARKING
            // ---------------------------------

            case MOVE_TO_FINISH:

                intake.setPower(0);

                runPath(
                        path1(),
                        PathState.FINISHED
                );

                break;

            // ---------------------------------
            // FINISHED
            // ---------------------------------

            case FINISHED:

                stopAllMechanisms();

                break;
        }
    }

    // =========================================
    // PATH EXECUTION
    // =========================================

    private void runPath(Path path, PathState nextState) {

        outtake.setVelocityRPM(0);

        if (!pathStarted) {

            follow(follower, path).schedule();

            pathStarted = true;
            pathWasBusy = false;
        }

        if (follower.isBusy()) {

            pathWasBusy = true;
        }

        if (pathWasBusy && !follower.isBusy()) {

            pathStarted = false;
            pathWasBusy = false;

            statePath = nextState;
        }
    }

    // =========================================
    // OUTTAKE EXECUTION
    // =========================================

    private void runOuttake(PathState nextState) {

        if (!outtakeStarted) {

            stateTimer.reset();
            feedTimer.reset();

            feedPhase = 0;

            outtakeStarted = true;
            spinupTimedOut = false;
        }

        outtake.setVelocityRPM(DEFAULT_RPM);

        switch (feedPhase) {

            // ---------------------------------
            // PHASE 0: WAIT FOR FLYWHEEL
            // ---------------------------------

            case 0:

                intake.setPower(0);

                servo.setServoPosition(STOPPER_CLOSED);

                if (outtake.isReady() && outtake.isVoltageValid()) {

                    feedPhase = 1;

                    feedTimer.reset();

                    servo.setServoPosition(STOPPER_OPEN);
                }

                else if (stateTimer.seconds() >= SPINUP_TIMEOUT) {

                    spinupTimedOut = true;

                    finishOuttake(nextState);
                }

                break;

            // ---------------------------------
            // PHASE 1: FIRST BATCH
            // ---------------------------------

            case 1:

                servo.setServoPosition(STOPPER_OPEN);

                intake.setPower(INTAKE_POWER);

                if (feedTimer.seconds() >= BALL_BATCH_TIME) {

                    intake.setPower(0);

                    servo.setServoPosition(STOPPER_CLOSED);

                    feedPhase = 2;

                    feedTimer.reset();
                }

                break;

            // ---------------------------------
            // PHASE 2: RECOVERY PAUSE
            // ---------------------------------

            case 2:

                intake.setPower(0);

                servo.setServoPosition(STOPPER_CLOSED);

                if (feedTimer.seconds() >= BETWEEN_BATCH_DELAY
                        && outtake.isReady()
                        && outtake.isVoltageValid()) {

                    feedPhase = 3;

                    feedTimer.reset();

                    servo.setServoPosition(STOPPER_OPEN);
                }

                else if (feedTimer.seconds() >= SPINUP_TIMEOUT) {

                    spinupTimedOut = true;

                    finishOuttake(nextState);
                }

                break;

            // ---------------------------------
            // PHASE 3: FINAL BATCH
            // ---------------------------------

            case 3:

                servo.setServoPosition(STOPPER_OPEN);

                intake.setPower(INTAKE_POWER);

                if (feedTimer.seconds() >= BALL_BATCH_TIME) {

                    finishOuttake(nextState);
                }

                break;
        }
    }

    // =========================================
    // OUTTAKE COMPLETION
    // =========================================

    private void finishOuttake(PathState nextState) {

        outtake.setVelocityRPM(0);

        intake.setPower(0);

        servo.setServoPosition(STOPPER_CLOSED);

        feedPhase = 0;

        outtakeStarted = false;

        statePath = nextState;
    }

    // =========================================
    // SHUTDOWN
    // =========================================

    private void stopAllMechanisms() {

        if (outtake != null) {
            outtake.setVelocityRPM(0);
        }

        if (intake != null) {
            intake.setPower(0);
        }

        if (servo != null) {

            servo.setServoPosition(STOPPER_CLOSED);

            servo.setServoflowerPosition(CLOSED_FLOWER);
        }

        if (drive != null) {
            drive.stop();
        }
    }

    // =========================================
    // PARKING PATH
    // =========================================

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }
    // =========================================
    // TELEMETRY
    // =========================================

    private void displayTelemetry() {

        telemetry.addData("Status", "Running");

        telemetry.addData("State", statePath);

        telemetry.addData("X", follower.pose().x());

        telemetry.addData("Y", follower.pose().y());

        telemetry.addData("Heading", follower.pose().heading());

        telemetry.addData("Follower Busy", follower.isBusy());

        telemetry.addData("Path Started", pathStarted);

        telemetry.addData("Path Was Busy", pathWasBusy);

        telemetry.addData("Outtake Started", outtakeStarted);

        telemetry.addData("Feed Phase", feedPhase);

        telemetry.addData("Feed Timer", feedTimer.seconds());

        telemetry.addData("Spinup Timer", stateTimer.seconds());

        telemetry.addData("Spinup Timed Out", spinupTimedOut);

        telemetry.addData("Target RPM", DEFAULT_RPM);

        outtake.addTelemetry(telemetry);

        if (follower.currentPath() != null) {

            telemetry.addData(
                    "Distance Remaining",
                    follower.distanceToEndpoint()
            );

            telemetry.addData(
                    "Path Index",
                    follower.pathIndex()
            );
        }

        telemetry.update();
    }
}
