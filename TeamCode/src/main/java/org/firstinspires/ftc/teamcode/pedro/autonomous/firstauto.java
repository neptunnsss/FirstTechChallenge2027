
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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@Autonomous(name = "firstauto", group = "Auto")
public class firstauto extends LinearOpMode {

    private Follower follower;
    private DriveSubsystem drive;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Positions





        private final Pose start = poseFactory.of(55.4449, 8.2888, 90);
        private final Pose path1 = poseFactory.of(16.149, 46.3959, 178.4668);
        private final Pose path1Control1 = poseFactory.of(55.5082, 45.5296, 0);
        private final Pose point2 = poseFactory.of(60.4704, 122.4133, 270);
        private final Pose point2Control1 = poseFactory.of(14.9091, 93.398, 0);
        private final Pose point2Segment1Start = poseFactory.of(60.4704, 122.4133, 180);
        private final Pose point2Segment1End = poseFactory.of(60.4704, 122.4133, 270);
        private final Pose point3 = poseFactory.of(46.2673, 117.7173, 90);
        private final Pose point4 = poseFactory.of(46.2673, 127.2316, 90);
        private final Pose point5 = poseFactory.of(60.6622, 121.9847, 270);
        private final Pose point6 = poseFactory.of(8.9878, 9.5286, -97.4874);
        private final Pose point6Control1 = poseFactory.of(19.9449, 94.3153, 0);
        private final Pose point7Start = poseFactory.of(8.9878, 9.5286, 270);
        private final Pose point7 = poseFactory.of(55.6194, 8.8163, 90);
        private final Pose point7Control1 = poseFactory.of(30.6422, 12.3372, 0);
        private final Pose point8 = poseFactory.of(11.8194, 95.6689, 116.7619);




    // Path states
    public enum PathState {
        STATE_1,
        STATE_2,
        STATE_3,
        FINISHED
    }

    private PathState statePath = PathState.STATE_1;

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

            // Update Pedro Pathing
            follower.update();

            // Update autonomous state machine
            StatePathUpdate();

            displayTelemetry();
        }

        drive.stop();
    }

    private void initializeHardware() {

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

            case STATE_1:

                if (!pathStarted) {
                    follow(follower,path1());
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.STATE_2;
                    pathStarted = false;
                }

                break;

            case STATE_2:

                if (!pathStarted) {
                    follow(follower,path2());
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.STATE_3;
                    pathStarted = false;
                }

                break;

            case STATE_3:

                if (!pathStarted) {
                    follow(follower,path2());
                    pathStarted = true;
                }

                if (!follower.isBusy()) {
                    statePath = PathState.FINISHED;
                    pathStarted = false;
                }

                break;

            case FINISHED:

                drive.stop();

                break;
        }
    }

    // First autonomous path
    public Path path1() {
        return Paths.curve(start, path1Control1, path1).tangent();
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).heading(Interpolator.piecewise().until(1, Interpolator.linear(point2Segment1Start, point2Segment1End)));
    }

    public Path path3() {
        return Paths.line(point2, point3).linear(point2, point3);
    }

    public Path path4() {
        return Paths.line(point3, point4).tangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).linear(point4, point5);
    }

    public Path path6() {
        return Paths.curve(point5, point6Control1, point6).tangent();
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.line(point7, point8).tangent();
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
