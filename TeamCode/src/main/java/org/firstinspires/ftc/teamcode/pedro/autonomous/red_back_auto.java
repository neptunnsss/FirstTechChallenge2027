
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

@Autonomous(name = "RedBackAuto", group = "Auto")
public class red_back_auto extends LinearOpMode {

    private Follower follower;
    private DriveSubsystem drive;
    private OuttakeSubsystem outtake;
    private IntakeSubsystem intake;
    private ElapsedTime timer = new ElapsedTime();
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private double[] DELAY = new double[]{3,1.5};



    private final Pose start = poseFactory.of(55.4449, 8.2888, 90);
    private final Pose path1 = poseFactory.of(16.149, 46.3959, 178.7391);
    private final Pose path1Control1 = poseFactory.of(55.5082, 45.5296, 0);
    private final Pose point2 = poseFactory.of(60.4704, 122.4133, 270);
    private final Pose point2Control1 = poseFactory.of(14.9091, 93.398, 0);
    private final Pose point2Control2 = poseFactory.of(25.4592, 122.5255, 0);
    private final Pose point2Segment1Start = poseFactory.of(60.4704, 122.4133, 180);
    private final Pose point2Segment1End = poseFactory.of(60.4704, 122.4133, 270);
    private final Pose point3Start = poseFactory.of(60.4704, 122.4133, 270);
    private final Pose point3 = poseFactory.of(46.6313, 133.0048, 90);
    private final Pose point3Control1 = poseFactory.of(50.3813, 116.7102, 0);
    private final Pose point4Start = poseFactory.of(46.6313, 133.0048, 90);
    private final Pose point4 = poseFactory.of(60.6622, 121.9847, 270);
    private final Pose point4Control1 = poseFactory.of(48.7681, 117.0656, 0);
    private final Pose point5 = poseFactory.of(7.7138, 22.0765, -98.4594);
    private final Pose point5Control1 = poseFactory.of(19.9449, 94.3153, 0);
    private final Pose point6Start = poseFactory.of(7.7138, 12.0765, 270);
    private final Pose point6 = poseFactory.of(55.6194, 8.8163, 90);
    private final Pose point6Control1 = poseFactory.of(32.0861, 18.4015, 0);
    private final Pose point7 = poseFactory.of(11.8194, 95.6689, 116.7619);






    // Path states
    public enum PathState {
        INITIAL_OUTTAKE,

        MOVE_TO_INTAKE1,

        STATE_3,
        STATE_4,
        STATE_5,
        OUTTAKE_2,
        MOVE_TO_INTAKE_2,
        MOVE_TO_OUTTAKE,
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

            case INITIAL_OUTTAKE:

                if (!pathStarted) {
                    timer.reset();
                    pathStarted = true;
                }

                if (timer.seconds() < DELAY[0]) {
                    outtake.setVelocityRPM(3700);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3700);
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
                intake.setPower(0.9);
                if (!pathStarted) {
                    follow(follower,path1()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.STATE_3;
                    pathStarted = false;
                }



                break;

            case STATE_3:
                intake.setPower(0);
                if (!pathStarted) {

                    follow(follower,path2()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.STATE_4;
                    pathStarted = false;
                }

                break;

            case STATE_4:
                intake.setPower(0.9);
                if (!pathStarted) {

                    follow(follower,path3()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.STATE_5;
                    pathStarted = false;
                }

                break;
            case STATE_5:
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
                    outtake.setVelocityRPM(3700);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3700);
                    intake.setPower(0.9);
                }

                else {
                    outtake.setVelocityRPM(0);
                    intake.setPower(0);

                    statePath = PathState.MOVE_TO_INTAKE_2;
                    pathStarted = false;
                }
                break;
            case MOVE_TO_INTAKE_2:
                intake.setPower(0.9);
                if (!pathStarted) {

                    follow(follower,path5()).schedule();
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.MOVE_TO_OUTTAKE;
                    pathStarted = false;
                }
                break;
            case MOVE_TO_OUTTAKE:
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
                    outtake.setVelocityRPM(3700);
                }

                else if (timer.seconds() < DELAY[0] + DELAY[1]) {
                    outtake.setVelocityRPM(3700);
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
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).tangent();
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2).heading(Interpolator.piecewise().until(1, Interpolator.linear(point2Segment1Start, point2Segment1End)));
    }

    public Path path3() {
        return Paths.curve(point3Start, point3Control1, point3).linear(point3Start, point3);
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5).tangent();
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).tangent();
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
