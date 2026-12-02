
package org.firstinspires.ftc.teamcode.pedro.autonomous;

import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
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
import com.pedropathing.ivy.Scheduler;

@Autonomous(name = "BleuBackAuto", group = "Auto")
public class blue_back_auto extends LinearOpMode {

    private Follower follower;
    private DriveSubsystem drive;
    private OuttakeSubsystem outtake;
    private IntakeSubsystem intake;
    private ElapsedTime timer = new ElapsedTime();
    private double[] DELAY = new double[]{3,1.5};



    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(79.401, 8.2129, 90);
    private final Pose path1 = poseFactory.of(85.1245, 122.5582, 270);
    private final Pose path1Control1 = poseFactory.of(138.6666, 80.4629, 0);
    private final Pose point2Start = poseFactory.of(85.1245, 122.5582, 270);
    private final Pose point2 = poseFactory.of(132.4329, 122.3517, 90);
    private final Pose point3 = poseFactory.of(132.9436, 132.5728, 87.1399);
    private final Pose point4 = poseFactory.of(79.0166, 8.5726, 90);
    private final Pose point4Control1 = poseFactory.of(108.6788, 66.538, 0);
    private final Pose point4Control2 = poseFactory.of(117.8368, 33.8534, 0);
    private final Pose point5Start = poseFactory.of(79.0166, 8.5726, 90);
    private final Pose point5 = poseFactory.of(129.9483, 94.3852, 0);
    private final Pose point5Control1 = poseFactory.of(108.7428, 30.51, 0);
    private final Pose point6Start = poseFactory.of(129.9483, 94.3852, 0);
    private final Pose point6 = poseFactory.of(79.1591, 8.1108, 90);
    private final Pose point6Control1 = poseFactory.of(127.3029, 42.706, 0);
    private final Pose point7 = poseFactory.of(130.3586, 25.4296, 18.6886);


    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.line(point2Start, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.curve(point3, point4Control1, point4Control2, point4).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).tangent();
    }




    // Path states
    public enum PathState {
        MOVE_TO_OUTTAKE1,
        INITIAL_OUTTAKE,

        MOVE_TO_INTAKE1,


        MOVE_TO_OUTTAKE2,
        MOVE_TO_FLOWER,
        OUTTAKE_2,
        MOVE_TO_INTAKE_2,
        MOVE_TO_OUTTAKE3,
        OUTTAKE_3,
        MOVE_TO_FINISH,
        FINISHED
    }

    private PathState statePath = PathState.INITIAL_OUTTAKE;

    private boolean pathStarted = false;

    @Override
    public void runOpMode() {

        telemetry.addData("Status", "Initializing...");
        telemetry.update();

        initializeHardware();

        telemetry.addData("Status", "Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            follower.update();
            Scheduler.execute();

            StatePathUpdate();

            displayTelemetry();
        }

        drive.stop();
    }

    private void initializeHardware() {
        outtake = new OuttakeSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        outtake.setPIDF(1.65,0,0,6.2);
        // Initialize drive subsystem
        drive = new DriveSubsystem(hardwareMap);

        // Initialize Pedro Pathing
        follower = Constants.create(hardwareMap);

        // Set starting position
        follower.setPose(start);
        follower.update();
    }

    private void StatePathUpdate() {

        switch (statePath) {

            case FINISHED:
                break;
            case MOVE_TO_OUTTAKE1:
                if (!pathStarted) {
                    follow(follower,path1()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.INITIAL_OUTTAKE;
                    pathStarted = false;
                }

                break;
            case INITIAL_OUTTAKE:

                if (!pathStarted) {
                    timer.reset();
                    pathStarted = true;
                }

                if (timer.seconds() < DELAY[0]) {
                    outtake.setVelocityRPM(3800);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3800);
                    intake.setPower(0.9);
                }

                else {
                    outtake.setVelocityRPM(0);
                    intake.setPower(0);

                    statePath = PathState.MOVE_TO_INTAKE1;
                    pathStarted = false;
                }

                break;



            case MOVE_TO_INTAKE1:
                intake.setPower(0);
                if (!pathStarted) {

                    follow(follower,path2()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.MOVE_TO_INTAKE_2;
                    pathStarted = false;
                }

                break;

            case MOVE_TO_INTAKE_2:
                intake.setPower(0.9);
                if (!pathStarted) {

                    follow(follower,path3()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.MOVE_TO_OUTTAKE2;
                    pathStarted = false;
                }

                break;
            case MOVE_TO_OUTTAKE2:
                intake.setPower(0);
                if (!pathStarted) {

                    follow(follower,path4()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.OUTTAKE_2;
                    pathStarted = false;
                }
                break;
            case OUTTAKE_2:
                if (!pathStarted) {
                    timer.reset();
                    pathStarted = true;
                }

                if (timer.seconds() < DELAY[0]) {
                    outtake.setVelocityRPM(3800);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3800);
                    intake.setPower(0.9);
                }

                else {
                    outtake.setVelocityRPM(0);
                    intake.setPower(0);

                    statePath = PathState.MOVE_TO_FLOWER;
                    pathStarted = false;
                }
                break;
            case MOVE_TO_FLOWER:
                intake.setPower(0.9);
                if (!pathStarted) {

                    follow(follower,path5()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.MOVE_TO_OUTTAKE3;
                    pathStarted = false;
                }
                break;
            case MOVE_TO_OUTTAKE3:
                intake.setPower(0);
                if (!pathStarted) {

                    follow(follower,path6()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.OUTTAKE_3;
                    pathStarted = false;
                }
                break;

            case OUTTAKE_3:
                if (!pathStarted) {
                    timer.reset();
                    pathStarted = true;
                }

                if (timer.seconds() < DELAY[0]) {
                    outtake.setVelocityRPM(3800);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3800);
                    intake.setPower(0.9);
                }

                else {
                    outtake.setVelocityRPM(0);
                    intake.setPower(0);

                    statePath = PathState.MOVE_TO_FINISH;
                    pathStarted = false;
                }
                break;
            case MOVE_TO_FINISH:
                if (!pathStarted) {

                    follow(follower,path7()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.FINISHED;
                    pathStarted = false;
                }
                break;

        }
    }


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

        if (drive != null) {
            telemetry.addData("FL Power", drive.fLeftMotor.getPower());
            telemetry.addData("FR Power", drive.fRightMotor.getPower());
            telemetry.addData("BL Power", drive.bLeftMotor.getPower());
            telemetry.addData("BR Power", drive.bRightMotor.getPower());
        }

        telemetry.update();
    }
}
