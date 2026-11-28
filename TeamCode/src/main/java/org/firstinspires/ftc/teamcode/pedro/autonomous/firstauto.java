package org.firstinspires.ftc.teamcode.pedro.autonomous;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;

@Autonomous(name = "firstauto", group = "Auto")
public class firstauto extends LinearOpMode {
    private final PoseFactory poses = PoseFactory.degrees();
    private final Pose start = poses.of(55.444898, 8.288776, 90);
    private Follower follower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;

    // Индексы соответствуют порядку участков в sequence из path.pp.json.
    private static final int[] WAIT_AFTER_MS = {1000, 1000, 0, 1000, 1000, 500, 0, 0};
    private static final double INTAKE_POWER = 0.9;
    private static final double PRELOAD_POWER = -0.6;
    private static final double FINAL_SHOT_POWER = -0.9;
    private static final int SHOOT_TIME_MS = 3000;

    private Path[] buildRoute() {
        Pose p1 = poses.of(16.148980, 46.395918, 180);
        Pose p2 = poses.of(60.470408, 122.413265, 270);
        Pose p3 = poses.of(46.267347, 117.717347, 90);
        Pose p4 = poses.of(46.267347, 127.231633, 90);
        Pose p5 = poses.of(60.662245, 121.984694, 270);
        Pose p6 = poses.of(8.987755, 9.528571, 270);
        Pose p7 = poses.of(55.619388, 8.816327, 90);
        Pose p8 = poses.of(11.819388, 95.668878, 0);

        return new Path[] {
                Paths.curve(start, poses.of(55.508163, 45.529592, 0), p1).tangent(),
                // В piecewise участка 2 один линейный интервал на весь путь.
                Paths.curve(p1, poses.of(14.909131, 93.398034, 0),
                        poses.of(25.459184, 122.525510, 0), p2).linear(p1, p2),
                Paths.line(p2, p3).linear(p2, p3),
                Paths.line(p3, p4).tangent(),
                Paths.line(p4, p5).linear(p4, p5),
                Paths.curve(p5, poses.of(19.944898, 94.315306, 0), p6).tangent(),
                Paths.curve(p6, poses.of(32.086064, 18.401482, 0), p7).linear(p6, p7),
                Paths.line(p7, p8).tangent()
        };
    }

    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        if (follower == null) {
            throw new IllegalStateException("Constants.create(hardwareMap) returned null. "
                    + "Use the follower configuration from your working Pedro tuning OpMode.");
        }
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        Path[] route = buildRoute();
        ElapsedTime pause = new ElapsedTime();

        try {
            follower.setPose(start);
            sleep(1000);
            while (opModeInInit()) {
                follower.update();
                telemetry.addData("Ready", "%d paths", route.length);
                telemetry.addData("Start (in, deg)", "%.2f, %.2f, %.0f",
                        start.x(), start.y(), Math.toDegrees(start.heading()));
                telemetry.update();
            }
            if (isStopRequested()) return;
            follower.setPose(start);
            follower.update();

            outtake.setPower(PRELOAD_POWER);
            pause.reset();
            while (opModeIsActive() && pause.milliseconds() < SHOOT_TIME_MS) {
                follower.update();
                report(0, "Preload shooter");
            }
            outtake.setPower(0);

            for (int i = 0; i < route.length && opModeIsActive(); i++) {
                intake.setPower((i == 0 || i == 2) ? INTAKE_POWER : 0);
                follower.follow(route[i]);
                do {
                    follower.update();
                    report(i, "Driving");
                } while (opModeIsActive() && (follower.following()
                        || (follower.holding() && follower.isBusy())));

                intake.setPower(0);
                pause.reset();
                while (pause.milliseconds() < WAIT_AFTER_MS[i] && opModeIsActive()) {
                    follower.update();
                    report(i, "Waiting");
                }
                if (i == 3 && opModeIsActive()) {
                    outtake.setPower(FINAL_SHOT_POWER);
                    pause.reset();
                    while (opModeIsActive() && pause.milliseconds() < SHOOT_TIME_MS) {
                        follower.update();
                        report(i, "Shooter");
                    }
                    outtake.setPower(0);
                }
            }
        } finally {
            intake.setPower(0);
            outtake.setPower(0);
            follower.stop();
            follower.drivetrain.stop();
        }
        if (!isStopRequested()) {
            telemetry.addData("Status", "Finished");
            telemetry.update();
        }
    }

    private void report(int index, String phase) {
        Pose pose = follower.pose();
        telemetry.addData("Path", "%d/%d", index + 1, WAIT_AFTER_MS.length);
        telemetry.addData("Phase", phase);
        telemetry.addData("Pose (in, deg)", "%.1f, %.1f, %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.update();
    }
}
