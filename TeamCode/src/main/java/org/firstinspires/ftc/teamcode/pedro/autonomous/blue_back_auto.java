
package org.firstinspires.ftc.teamcode.pedro.autonomous;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;

@Autonomous(name = "BlueBackAuto", group = "Auto")
public class blue_back_auto extends LinearOpMode {

    private Follower follower;
    private DriveSubsystem drive;
    private OuttakeSubsystem outtake;
    private IntakeSubsystem intake;

    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();


    private static final double P = 34.99;
    private static final double I = 0.0;
    private static final double D = 0.0;
    private static final double F_BASE = 13.8;

    private static final double SHOOT_RPM = 3550;
    private static final double FEED_TIME = 1.5;
    private static final double SPINUP_TIMEOUT = 5.0;


    private boolean pathStarted = false;
    private boolean pathWasBusy = false;
    private boolean feedStarted = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Positions

    private final Pose start =
            poseFactory.of(78.219, 7.5079, 90);

    private final Pose path1 =
            poseFactory.of(84.3955, 131.4119, 270);

    private final Pose path1Control1 =
            poseFactory.of(138.6666, 80.4629, 0);

    private final Pose point2Start =
            poseFactory.of(84.3955, 131.4119, 270);

    private final Pose point2 =
            poseFactory.of(132.9744, 121.8203, 90);

    private final Pose point3 =
            poseFactory.of(132.9436, 132.5728, 90.164);

    private final Pose point4 =
            poseFactory.of(75.6843, 7.9853, 90);

    private final Pose point4Control1 =
            poseFactory.of(108.6788, 66.538, 0);

    private final Pose point4Control2 =
            poseFactory.of(117.8368, 33.8534, 0);

    private final Pose point5Start =
            poseFactory.of(75.6843, 7.9853, 90);

    private final Pose point5 =
            poseFactory.of(129.9483, 94.3852, 0);

    private final Pose point5Control1 =
            poseFactory.of(108.7428, 30.51, 0);

    private final Pose point6Start =
            poseFactory.of(129.9483, 94.3852, 0);

    private final Pose point6 =
            poseFactory.of(76.7679, 7.9878, 90);

    private final Pose point6Control1 =
            poseFactory.of(127.3029, 42.706, 0);

    private final Pose point7 =
            poseFactory.of(130.3586, 25.4296, 18.0282);


    // Paths

    public Path path1() {
        return Paths.curve(start, path1Control1, path1)
                .linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2)
                .linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3)
                .tangent();
    }

    public Path path4() {
        return Paths.curve(
                point3,
                point4Control1,
                point4Control2,
                point4
        ).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5)
                .linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6)
                .linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7)
                .tangent();
    }


    // State machine

    public enum PathState {
        MOVE_TO_OUTTAKE1,
        INITIAL_OUTTAKE,

        MOVE_TO_INTAKE1,
        MOVE_TO_INTAKE_2,

        MOVE_TO_OUTTAKE2,
        OUTTAKE_2,

        MOVE_TO_FLOWER,
        MOVE_TO_OUTTAKE3,

        OUTTAKE_3,

        MOVE_TO_FINISH,
        FINISHED
    }

    private PathState statePath = PathState.MOVE_TO_OUTTAKE1;


    @Override
    public void runOpMode() {

        telemetry.addData("Status", "Initializing...");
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


    // Hardware initialization

    private void initializeHardware() {

        outtake = new OuttakeSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        drive = new DriveSubsystem(hardwareMap);

        outtake.setPIDF(P, I, D, F_BASE);

        follower = Constants.create(hardwareMap);

        follower.setPose(start);
        follower.update();
    }


    // State machine update

    private void updateStateMachine() {

        switch (statePath) {

            case MOVE_TO_OUTTAKE1:
                runPath(
                        path1(),
                        PathState.INITIAL_OUTTAKE,
                        0
                );
                break;


            case INITIAL_OUTTAKE:
                runOuttake(PathState.MOVE_TO_INTAKE1);
                break;


            case MOVE_TO_INTAKE1:
                runPath(
                        path2(),
                        PathState.MOVE_TO_INTAKE_2,
                        0
                );
                break;


            case MOVE_TO_INTAKE_2:
                runPath(
                        path3(),
                        PathState.MOVE_TO_OUTTAKE2,
                        0.9
                );
                break;


            case MOVE_TO_OUTTAKE2:
                runPath(
                        path4(),
                        PathState.OUTTAKE_2,
                        0.2
                );
                break;


            case OUTTAKE_2:
                runOuttake(PathState.MOVE_TO_FLOWER);
                break;


            case MOVE_TO_FLOWER:
                runPath(
                        path5(),
                        PathState.MOVE_TO_OUTTAKE3,
                        0.9
                );
                break;


            case MOVE_TO_OUTTAKE3:
                runPath(
                        path6(),
                        PathState.OUTTAKE_3,
                        0
                );
                break;


            case OUTTAKE_3:
                runOuttake(PathState.MOVE_TO_FINISH);
                break;


            case MOVE_TO_FINISH:
                runPath(
                        path7(),
                        PathState.FINISHED,
                        0
                );
                break;


            case FINISHED:
                stopAllMechanisms();
                break;
        }
    }


    // Path execution

    private void runPath(
            Path path,
            PathState nextState,
            double intakePower
    ) {

        outtake.setVelocityRPM(0);
        intake.setPower(intakePower);

        if (!pathStarted) {

            follow(follower, path).schedule();

            pathStarted = true;
            pathWasBusy = false;

            return;
        }

        if (follower.isBusy()) {
            pathWasBusy = true;
        }

        if (pathWasBusy && !follower.isBusy()) {

            statePath = nextState;

            pathStarted = false;
            pathWasBusy = false;
        }
    }


    // Outtake execution

    private void runOuttake(PathState nextState) {

        if (!pathStarted) {

            timer.reset();
            feedTimer.reset();

            feedStarted = false;
            pathStarted = true;
        }

        // Maintain target RPM every loop.

        outtake.setVelocityRPM(SHOOT_RPM);

        // Wait until the flywheel reaches its target.

        if (!feedStarted) {

            intake.setPower(0);

            if (outtake.isReady() && outtake.isVoltageValid()) {

                feedStarted = true;
                feedTimer.reset();

                intake.setPower(0.9);
            }

            // Prevent an indefinite spin-up wait.

            else if (timer.seconds() >= SPINUP_TIMEOUT) {

                finishOuttake(nextState);
            }

            return;
        }

        // Feed while the flywheel remains at target RPM.

        intake.setPower(0.9);

        if (feedTimer.seconds() >= FEED_TIME) {

            finishOuttake(nextState);
        }
    }


    private void finishOuttake(PathState nextState) {

        outtake.setVelocityRPM(0);
        intake.setPower(0);

        statePath = nextState;

        pathStarted = false;
        feedStarted = false;
    }


    // Stop all mechanisms

    private void stopAllMechanisms() {

        if (outtake != null) {
            outtake.setVelocityRPM(0);
        }

        if (intake != null) {
            intake.setPower(0);
        }

        if (drive != null) {
            drive.stop();
        }
    }


    // Telemetry

    private void displayTelemetry() {

        telemetry.addData("Status", "Running");
        telemetry.addData("Path State", statePath);

        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading", follower.pose().heading());

        telemetry.addData("Follower Busy", follower.isBusy());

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

        if (outtake != null) {
            outtake.addTelemetry(telemetry);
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

        telemetry.addData("Feed Started", feedStarted);

        if (pathStarted && !feedStarted &&
                (statePath == PathState.INITIAL_OUTTAKE ||
                        statePath == PathState.OUTTAKE_2 ||
                        statePath == PathState.OUTTAKE_3)) {

            telemetry.addData(
                    "Spinup Time",
                    timer.seconds()
            );
        }

        if (feedStarted) {
            telemetry.addData(
                    "Feed Time",
                    feedTimer.seconds()
            );
        }

        telemetry.update();
    }
}
