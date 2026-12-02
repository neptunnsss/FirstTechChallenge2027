package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

@TeleOp(name = "Outtake PIDF Tuner", group = "Tuning")
public class FlywheelPIDFTuner extends LinearOpMode {

    private static final int MAX_RPM = 4800;
    private static final int RPM_STEP = 50;

    private static final String[] GAIN_NAMES = {
            "P", "I", "D", "F"
    };

    private static final double[] STEPS = {
            10, 1, 0.1, 0.01, 0.001, 0.0001
    };

    private IntakeSubsystem intake;

    @Override
    public void runOpMode() {

        OuttakeSubsystem outtake = new OuttakeSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);

        try {
            double[] gains = {
                    outtake.getTargetP(),
                    outtake.getTargetI(),
                    outtake.getTargetD(),
                    outtake.getTargetF()
            };

            int selectedGain = 0;
            int stepIndex = 3;
            int targetRPM = 3000;
            boolean running = false;

            Gamepad previous = new Gamepad();
            Gamepad current = new Gamepad();

            outtake.stop();
            intake.setPower(0);

            outtake.setPIDF(
                    gains[0],
                    gains[1],
                    gains[2],
                    gains[3]
            );

            telemetry.addLine(
                    "Outtake PIDF Tuner | Press START, then X to run"
            );
            telemetry.update();

            waitForStart();

            current.copy(gamepad1);

            while (opModeIsActive()) {

                Gamepad swap = previous;
                previous = current;
                current = swap;

                current.copy(gamepad1);

                controlIntake();

                if (current.x && !previous.x) {
                    running = !running;
                }

                if (current.dpad_up && !previous.dpad_up) {
                    targetRPM = Math.min(
                            MAX_RPM,
                            targetRPM + RPM_STEP
                    );
                }

                if (current.dpad_down && !previous.dpad_down) {
                    targetRPM = Math.max(
                            0,
                            targetRPM - RPM_STEP
                    );
                }

                if (current.dpad_right && !previous.dpad_right) {
                    selectedGain = (selectedGain + 1) % gains.length;
                }

                if (current.dpad_left && !previous.dpad_left) {
                    selectedGain =
                            (selectedGain + gains.length - 1) % gains.length;
                }

                if (current.y && !previous.y) {
                    stepIndex = (stepIndex + 1) % STEPS.length;
                }

                boolean increase = current.a && !previous.a;
                boolean decrease = current.b && !previous.b;

                if (increase != decrease) {

                    double delta = increase
                            ? STEPS[stepIndex]
                            : -STEPS[stepIndex];

                    gains[selectedGain] = Math.max(
                            0,
                            gains[selectedGain] + delta
                    );

                    outtake.setPIDF(
                            gains[0],
                            gains[1],
                            gains[2],
                            gains[3]
                    );
                }

                int commandedRPM = running ? targetRPM : 0;

                if (running) {
                    outtake.setVelocityRPM(commandedRPM);
                } else {
                    outtake.stop();
                }

                double rpm1 = outtake.getRPM1();
                double rpm2 = outtake.getRPM2();

                double averageRPM = (rpm1 + rpm2) / 2.0;

                telemetry.addData(
                        "Status",
                        running ? "RUNNING" : "STOPPED"
                );

                telemetry.addData(
                        "Selected / commanded RPM",
                        "%d / %d",
                        targetRPM,
                        commandedRPM
                );

                telemetry.addData(
                        "Motor 1 / motor 2 RPM",
                        "%.1f / %.1f",
                        rpm1,
                        rpm2
                );

                telemetry.addData(
                        "Average RPM",
                        "%.1f",
                        averageRPM
                );

                telemetry.addData(
                        "Error RPM (command - average)",
                        "%.1f",
                        commandedRPM - averageRPM
                );

                telemetry.addData(
                        "Motor difference RPM",
                        "%.1f",
                        Math.abs(rpm1 - rpm2)
                );

                telemetry.addData(
                        "P / I / D / F",
                        "%.5f / %.5f / %.5f / %.5f",
                        gains[0],
                        gains[1],
                        gains[2],
                        gains[3]
                );

                telemetry.addData(
                        "Editing",
                        "%s | step %.4f",
                        GAIN_NAMES[selectedGain],
                        STEPS[stepIndex]
                );

                telemetry.addLine(
                        "X run/stop | Up/Down RPM | Left/Right gain"
                );

                telemetry.addLine(
                        "A increase | B decrease | Y change step"
                );

                telemetry.update();
                idle();
            }

        } finally {
            outtake.stop();
            intake.setPower(0);
        }
    }

    private void controlIntake() {

        double intakePower = 0;

        if (gamepad1.right_trigger > 0.1) {
            intakePower = gamepad1.right_trigger;

        } else if (gamepad1.left_trigger > 0.1) {
            intakePower = -gamepad1.left_trigger;
        }

        intakePower = intakePower * 0.9;
        intake.setPower(intakePower);
    }
}