
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;

@TeleOp(name = "Outtake PIDF Tuner", group = "Tuning")
public class FlywheelPIDFTuner extends LinearOpMode {

    private OuttakeSubsystem outtake;

    private double targetRPM = 3000;

    private boolean running = false;

    private int selectedGain = 0;
    private int stepIndex = 3;

    private final double[] steps = {
            10, 1, 0.1, 0.01, 0.001, 0.0001
    };

    private final String[] gainNames = {
            "P", "I", "D", "F"
    };

    private double p, i, d, f;

    private boolean lastX, lastA, lastB, lastY;
    private boolean lastUp, lastDown;
    private boolean lastLeft, lastRight;

    @Override
    public void runOpMode() {

        outtake = new OuttakeSubsystem(hardwareMap);

        p = outtake.getTargetP();
        i = outtake.getTargetI();
        d = outtake.getTargetD();
        f = outtake.getTargetF();

        telemetry.addLine("OUTTAKE PIDF TUNER");
        telemetry.addLine("Waiting for start...");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // START / STOP
            if (gamepad1.x && !lastX) {
                running = !running;
            }
            lastX = gamepad1.x;

            // TARGET RPM
            if (gamepad1.dpad_up && !lastUp) {
                targetRPM += 50;
            }
            lastUp = gamepad1.dpad_up;

            if (gamepad1.dpad_down && !lastDown) {
                targetRPM -= 50;
            }
            lastDown = gamepad1.dpad_down;

            targetRPM = Math.max(0, Math.min(6000, targetRPM));

            // SELECT PIDF
            if (gamepad1.dpad_right && !lastRight) {
                selectedGain = (selectedGain + 1) % 4;
            }
            lastRight = gamepad1.dpad_right;

            if (gamepad1.dpad_left && !lastLeft) {
                selectedGain = (selectedGain + 3) % 4;
            }
            lastLeft = gamepad1.dpad_left;

            // CHANGE STEP SIZE
            if (gamepad1.y && !lastY) {
                stepIndex = (stepIndex + 1) % steps.length;
            }
            lastY = gamepad1.y;

            // INCREASE GAIN
            if (gamepad1.a && !lastA) {
                changeGain(steps[stepIndex]);
                applyPIDF();
            }
            lastA = gamepad1.a;

            // DECREASE GAIN
            if (gamepad1.b && !lastB) {
                changeGain(-steps[stepIndex]);
                applyPIDF();
            }
            lastB = gamepad1.b;

            // CONTROL FLYWHEEL
            if (running) {
                outtake.setVelocityRPM(targetRPM);
            } else {
                outtake.stop();
            }

            // VELOCITY MEASUREMENTS
            double rpm1 = outtake.getRPM1();
            double rpm2 = outtake.getRPM2();
            double averageRPM = outtake.getAverageRPM();

            double error = targetRPM - averageRPM;

            // TELEMETRY
            telemetry.addLine("===== OUTTAKE PIDF =====");

            telemetry.addData("Status",
                    running ? "RUNNING" : "STOPPED");

            telemetry.addData("Target RPM", "%.1f", targetRPM);

            telemetry.addData("Motor 1 RPM", "%.1f", rpm1);
            telemetry.addData("Motor 2 RPM", "%.1f", rpm2);
            telemetry.addData("Average RPM", "%.1f", averageRPM);

            telemetry.addData("Velocity Error", "%.1f", error);

            telemetry.addData("Motor Difference",
                    "%.1f", Math.abs(rpm1 - rpm2));

            telemetry.addLine("------------------------");

            telemetry.addData("P", "%.5f", p);
            telemetry.addData("I", "%.5f", i);
            telemetry.addData("D", "%.5f", d);
            telemetry.addData("F", "%.5f", f);

            telemetry.addLine("------------------------");

            telemetry.addData("Selected Gain",
                    gainNames[selectedGain]);

            telemetry.addData("Adjustment Step",
                    steps[stepIndex]);

            telemetry.addLine("------------------------");

            telemetry.addLine("X: Start / Stop");
            telemetry.addLine("Dpad Up/Down: Target RPM");
            telemetry.addLine("Dpad Left/Right: Select Gain");
            telemetry.addLine("A/B: Adjust Gain");
            telemetry.addLine("Y: Change Step");

            telemetry.update();

            idle();
        }

        outtake.stop();
    }

    private void applyPIDF() {
        outtake.setPIDF(p, i, d, f);
    }

    private void changeGain(double amount) {

        switch (selectedGain) {

            case 0:
                p = Math.max(0, p + amount);
                break;

            case 1:
                i = Math.max(0, i + amount);
                break;

            case 2:
                d = Math.max(0, d + amount);
                break;

            case 3:
                f = Math.max(0, f + amount);
                break;
        }
    }
}
