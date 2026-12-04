package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;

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

    private static final double STOPPER_CLOSED = 0.25;
    private static final double STOPPER_OPEN = 0.60;

    @Override
    public void runOpMode() {
        OuttakeSubsystem outtake = null;
        IntakeSubsystem intake = null;
        Servo stopper = null;

        try {
            stopper = hardwareMap.get(Servo.class, "stopper");
            stopper.setPosition(STOPPER_CLOSED);

            outtake = new OuttakeSubsystem(hardwareMap);

            intake = new IntakeSubsystem(hardwareMap);
            intake.setPower(0);

            // Базовые коэффициенты, без поправки на напряжение.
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

            telemetry.setMsTransmissionInterval(100);
            telemetry.addLine("START, then X: run/stop flywheel");
            telemetry.addLine(
                    "Voltage compensation ON; tune BASE gains at 12 V reference"
            );
            telemetry.addLine(
                    "LB: feed only at ready speed | Triggers: intake"
            );
            telemetry.addLine(
                    "RPM conversion fixed: /60. Retune RPM and PIDF."
            );
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            current.copy(gamepad1);

            while (opModeIsActive()) {
                Gamepad swap = previous;
                previous = current;
                current = swap;

                current.copy(gamepad1);

                // X: включение / выключение маховика.
                if (current.x && !previous.x) {
                    running = !running;
                }

                // Изменение целевой скорости.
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

                // Выбор коэффициента P / I / D / F.
                if (current.dpad_right && !previous.dpad_right) {
                    selectedGain =
                            (selectedGain + 1) % gains.length;
                }

                if (current.dpad_left && !previous.dpad_left) {
                    selectedGain =
                            (selectedGain + gains.length - 1)
                                    % gains.length;
                }

                // Изменение шага настройки.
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

                    // Передаём BASE F.
                    // Поправку 12/V применяет сам OuttakeSubsystem.
                    outtake.setPIDF(
                            gains[0],
                            gains[1],
                            gains[2],
                            gains[3]
                    );
                }

                // Вызывается каждый цикл, даже при выключенном маховике.
                // Внутри обновляются напряжение, Applied F и готовность.
                outtake.setVelocityRPM(
                        running ? targetRPM : 0
                );

                if (!outtake.isVoltageValid()) {
                    // После восстановления датчика нужно снова нажать X.
                    running = false;
                }

                // LB: подача только после достижения нужных оборотов.
                boolean feed =
                        current.left_bumper
                                && running
                                && outtake.isReady();

                stopper.setPosition(
                        feed ? STOPPER_OPEN : STOPPER_CLOSED
                );

                double intakePower =
                        current.right_trigger > 0.1
                                ? current.right_trigger
                                : current.left_trigger > 0.1
                                ? -current.left_trigger
                                : 0;

                intake.setPower(intakePower * 0.9);

                telemetry.addData(
                        "Status",
                        !outtake.isVoltageValid()
                                ? "VOLTAGE SENSOR ERROR"
                                : !running
                                ? "STOPPED"
                                : outtake.isReady()
                                ? "READY"
                                : "SPINNING UP"
                );

                telemetry.addData(
                        "Battery / reference V",
                        "%.2f / %.2f",
                        outtake.getBatteryVoltage(),
                        OuttakeSubsystem.REFERENCE_VOLTAGE
                );

                telemetry.addData(
                        "Base F / applied F",
                        "%.5f / %.5f",
                        gains[3],
                        outtake.getAppliedF()
                );

                telemetry.addData(
                        "Selected / commanded RPM",
                        "%d / %.0f",
                        targetRPM,
                        outtake.getTargetRPM()
                );

                telemetry.addData(
                        "Motor 1 / 2 RPM",
                        "%.1f / %.1f",
                        outtake.getRPM1(),
                        outtake.getRPM2()
                );

                telemetry.addData(
                        "Error 1 / 2 RPM",
                        "%.1f / %.1f",
                        outtake.getTargetRPM() - outtake.getRPM1(),
                        outtake.getTargetRPM() - outtake.getRPM2()
                );

                telemetry.addData(
                        "BASE P / I / D / F",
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
                        "A increase | B decrease | Y step | LB feed when READY"
                );

                telemetry.addLine(
                        "Copy BASE gains to OuttakeSubsystem.DEFAULT_*; changes are not saved"
                );

                telemetry.update();
                idle();
            }
        } finally {
            try {
                if (outtake != null) {
                    outtake.stop();
                }
            } finally {
                try {
                    if (intake != null) {
                        intake.setPower(0);
                    }
                } finally {
                    if (stopper != null) {
                        stopper.setPosition(STOPPER_CLOSED);
                    }
                }
            }
        }
    }
}