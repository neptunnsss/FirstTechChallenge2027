
package org.firstinspires.ftc.teamcode.pedro.autonomous;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import com.pedropathing.ivy.Scheduler;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ServoSubsystem;

@Autonomous(name = "RedBackAuto", group = "Auto")

public class red_back_auto extends LinearOpMode {

    // =========================================
    // MECHANISM CONSTANTS
    // =========================================


    private static final double OPEN_FLOWER = 0.6;
    private static final double CLOSED_FLOWER = 0.19;
    private static final double STOPPER_OPEN = 0.6;
    private static final double STOPPER_CLOSED = 0.1;

    private static final int DEFAULT_RPM = 3250;

    private static final double INTAKE_POWER = 0.9;
    private static final double SLOW_INTAKE_POWER = 0.1;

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
    private final ElapsedTime intakeHoldTimer = new ElapsedTime();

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
    // 1 = feeding first two balls
    // 2 = recovery pause
    // 3 = feeding final two balls

    private int feedPhase = 0;

    // =========================================
    // STATE MACHINE
    // =========================================

    public enum PathState {


        INITIAL_OUTTAKE,

        MOVE_TO_INTAKE_1,
        MOVE_TO_SHOOTING_POSITION_1,

        OUTTAKE_1,

        MOVE_TO_INTAKE_2,
        MOVE_TO_SHOOTING_POSITION_2,

        OUTTAKE_2,

        MOVE_TO_INTAKE_3,
        HOLD_AT_INTAKE_3,
        RETURN_TO_SHOOTING_POSITION,

        OUTTAKE_3,

        MOVE_TO_FINISH,

        FINISHED
    }

    private PathState statePath = PathState.INITIAL_OUTTAKE;

    // =========================================
    // FIELD POSITIONS
    // =========================================

    private final Pose start =
            poseFactory.of(55.4449, 8.2888, 90);

    private final Pose path1 =
            poseFactory.of(22.8284, 45.0327, 169.2923);

    private final Pose path1Control1 =
            poseFactory.of(55.5082, 45.5296, 0);

    private final Pose point2 =
            poseFactory.of(52.9301, 118.9346, 270);

    private final Pose point2Control1 =
            poseFactory.of(14.9091, 93.398, 0);

    private final Pose point2Control2 =
            poseFactory.of(25.4592, 122.5255, 0);

    private final Pose point2Segment1Start =
            poseFactory.of(52.9301, 118.9346, 180);

    private final Pose point2Segment1End =
            poseFactory.of(52.9301, 118.9346, 270);

    private final Pose point3Start =
            poseFactory.of(52.9301, 118.9346, 270);

    private final Pose point3 =
            poseFactory.of(55.0743, 126.7445, 90);

    private final Pose point3Control1 =
            poseFactory.of(44.4256, 110.8343, 0);

    private final Pose point4Start =
            poseFactory.of(47.0743, 126.7443, 90);

    private final Pose point4 =
            poseFactory.of(62.8772, 119.1332, 270);

    private final Pose point4Control1 =
            poseFactory.of(44.0449, 110.7418, 0);

    private final Pose point5 =
            poseFactory.of(7.7138, 12.0765, -98.4594);

    private final Pose point5Control1 =
            poseFactory.of(19.9449, 94.3153, 0);

    private final Pose point6Start =
            poseFactory.of(7.7138, 12.0765, 270);

    private final Pose point6 =
            poseFactory.of(55.6194, 8.8163, 90);

    private final Pose point6Control1 =
            poseFactory.of(32.0861, 18.4015, 0);

    private final Pose point7 =
            poseFactory.of(11.8194, 95.6689, 116.7619);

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
    //TODO:добавь паузы в интейки и подпровавь batch shots
    private void updateStateMachine() {

        switch (statePath) {

            case INITIAL_OUTTAKE:

                runOuttake(PathState.MOVE_TO_INTAKE_1);

                break;

            case MOVE_TO_INTAKE_1:

                servo.setServoflowerPosition(CLOSED_FLOWER);
                intake.setPower(INTAKE_POWER);

                runPath(
                        path1(),
                        PathState.MOVE_TO_SHOOTING_POSITION_1
                );

                break;

            case MOVE_TO_SHOOTING_POSITION_1:

                servo.setServoflowerPosition(OPEN_FLOWER);
                intake.setPower(SLOW_INTAKE_POWER);

                runPath(
                        path2(),
                        PathState.OUTTAKE_1
                );

                break;

            case OUTTAKE_1:

                runOuttake(PathState.MOVE_TO_INTAKE_2);

                break;

            case MOVE_TO_INTAKE_2:

                servo.setServoflowerPosition(CLOSED_FLOWER);
                intake.setPower(INTAKE_POWER);

                runPath(
                        path3(),
                        PathState.MOVE_TO_SHOOTING_POSITION_2
                );

                break;

            case MOVE_TO_SHOOTING_POSITION_2:

                servo.setServoflowerPosition(OPEN_FLOWER);
                intake.setPower(SLOW_INTAKE_POWER);

                runPath(
                        path4(),
                        PathState.OUTTAKE_2
                );

                break;

            case OUTTAKE_2:

                runOuttake(PathState.MOVE_TO_INTAKE_3);

                break;

            case MOVE_TO_INTAKE_3:

                servo.setServoflowerPosition(OPEN_FLOWER);
                intake.setPower(INTAKE_POWER);

                runPath(path5(), PathState.HOLD_AT_INTAKE_3);

                break;
            case HOLD_AT_INTAKE_3:

                // Keep drivetrain stationary
                drive.stop();

                // Continue collecting balls
                intake.setPower(INTAKE_POWER);

                telemetry.addData(
                        "Intake Hold Timer",
                        intakeHoldTimer.seconds()
                );

                if (intakeHoldTimer.seconds() >= 1.0) {

                    intake.setPower(0);

                    statePath = PathState.RETURN_TO_SHOOTING_POSITION;
                }

                break;

            case RETURN_TO_SHOOTING_POSITION:

                servo.setServoflowerPosition(OPEN_FLOWER);
                intake.setPower(SLOW_INTAKE_POWER + 0.3);

                runPath(
                        path6(),
                        PathState.OUTTAKE_3
                );

                break;

            case OUTTAKE_3:

                runOuttake(PathState.MOVE_TO_FINISH);

                break;

            case MOVE_TO_FINISH:

                runPath(
                        path7(),
                        PathState.FINISHED
                );

                break;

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

            // Start the 2-second timer when path5 finishes
            if (nextState == PathState.HOLD_AT_INTAKE_3) {
                intakeHoldTimer.reset();
            }

            statePath = nextState;
        }
    }

    // =========================================
    // OUTTAKE EXECUTION
    // =========================================

    private void runOuttake(PathState nextState) {

        // Initialize a new shooting cycle.
        if (!outtakeStarted) {

            stateTimer.reset();
            feedTimer.reset();

            feedPhase = 0;

            outtakeStarted = true;
            spinupTimedOut = false;
        }

        // Maintain target RPM on every loop.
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
            // PHASE 1: FIRST TWO BALLS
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

                // Wait at least 0.3 seconds.
                // Also require the flywheel to recover.
                if (feedTimer.seconds() >= BETWEEN_BATCH_DELAY
                        && outtake.isReady()
                        && outtake.isVoltageValid()) {

                    feedPhase = 3;
                    feedTimer.reset();

                    servo.setServoPosition(STOPPER_OPEN);
                }

                // Prevent an indefinite recovery wait.
                else if (feedTimer.seconds() >= SPINUP_TIMEOUT) {

                    spinupTimedOut = true;

                    finishOuttake(nextState);
                }

                break;

            // ---------------------------------
            // PHASE 3: FINAL TWO BALLS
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
    // PATH DEFINITIONS
    // =========================================

    public Path path1() {

        return Paths.curve(
                start,
                path1Control1,
                path1
        ).tangent();
    }

    public Path path2() {

        return Paths.curve(
                path1,
                point2Control1,
                point2Control2,
                point2
        ).heading(
                Interpolator.piecewise()
                        .until(
                                1,
                                Interpolator.linear(
                                        point2Segment1Start,
                                        point2Segment1End
                                )
                        )
        );
    }

    public Path path3() {

        return Paths.curve(
                point3Start,
                point3Control1,
                point3
        ).linear(point3Start, point3);
    }

    public Path path4() {

        return Paths.curve(
                point4Start,
                point4Control1,
                point4
        ).linear(point4Start, point4);
    }

    public Path path5() {

        return Paths.curve(
                point4,
                point5Control1,
                point5
        ).tangent();
    }

    public Path path6() {

        return Paths.curve(
                point6Start,
                point6Control1,
                point6
        ).linear(point6Start, point6);
    }

    public Path path7() {

        return Paths.line(
                point6,
                point7
        ).tangent();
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

        telemetry.addData(
                "Feed Timer",
                feedTimer.seconds()
        );

        telemetry.addData(
                "Spinup Timer",
                stateTimer.seconds()
        );

        telemetry.addData(
                "Spinup Timed Out",
                spinupTimedOut
        );

        telemetry.addData(
                "Target RPM",
                DEFAULT_RPM
        );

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

        if (drive != null) {

            telemetry.addData(
                    "FL Power",
                    drive.fLeftMotor.getPower()
            );

            telemetry.addData(
                    "FR Power",
                    drive.fRightMotor.getPower()
            );

            telemetry.addData(
                    "BL Power",
                    drive.bLeftMotor.getPower()
            );

            telemetry.addData(
                    "BR Power",
                    drive.bRightMotor.getPower()
            );
        }

        telemetry.update();
    }
}
