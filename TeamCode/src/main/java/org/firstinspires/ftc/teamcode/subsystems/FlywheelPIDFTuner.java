package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.VoltageSensor;

@TeleOp(name = "Outtake PIDF Tuner", group = "Tuning")
public class FlywheelPIDFTuner extends LinearOpMode {

    private static final int MAX_RPM = 4800;
    private static final int RPM_STEP = 50;

    // При настройке заново оставь 12.0.
    // Для старых коэффициентов укажи напряжение их настройки.
    private static final double REFERENCE_VOLTAGE = 12.0;

    private static final String VOLTAGE_SENSOR_NAME = "Control Hub";

    // Обновление компенсации каждые 100 мс.
    private static final long VOLTAGE_UPDATE_NS = 100_000_000L;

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

        try {
            outtake.stop();

            intake = new IntakeSubsystem(hardwareMap);
            intake.setPower(0);

            VoltageSensor battery = hardwareMap.get(
                    VoltageSensor.class,
                    VOLTAGE_SENSOR_NAME
            );

            // Здесь хранятся только БАЗОВЫЕ коэффициенты.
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
            boolean voltageValid = false;
            boolean hasVoltageSample = false;

            double voltage = Double.NaN;
            double appliedF = Double.NaN;

            long lastVoltageUpdate = 0;

            Gamepad previous = new Gamepad();
            Gamepad current = new Gamepad();

            telemetry.addLine(
                    "Outtake PIDF Tuner | START, then X to run"
            );
            telemetry.addData(
                    "Reference voltage",
                    "%.2f V",
                    REFERENCE_VOLTAGE
            );
            telemetry.addLine("Tune and save BASE F, not Applied F");
            telemetry.update();

            waitForStart();

            if (isStopRequested()) return;

            current.copy(gamepad1);

            while (opModeIsActive()) {
                Gamepad swap = previous;
                previous = current;
                current = swap;

                current.copy(gamepad1);

                controlIntake();

                // Запуск / остановка.
                if (current.x && !previous.x) {
                    running = !running;
                }

                // Изменение целевых RPM.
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

                // Выбор коэффициента.
                if (current.dpad_right && !previous.dpad_right) {
                    selectedGain = (selectedGain + 1) % gains.length;
                }

                if (current.dpad_left && !previous.dpad_left) {
                    selectedGain =
                            (selectedGain + gains.length - 1)
                                    % gains.length;
                }

                // Выбор шага изменения.
                if (current.y && !previous.y) {
                    stepIndex = (stepIndex + 1) % STEPS.length;
                }

                boolean increase = current.a && !previous.a;
                boolean decrease = current.b && !previous.b;
                boolean gainsChanged = increase != decrease;

                if (gainsChanged) {
                    double delta = increase
                            ? STEPS[stepIndex]
                            : -STEPS[stepIndex];

                    gains[selectedGain] = Math.max(
                            0,
                            gains[selectedGain] + delta
                    );
                }

                // Обновляем при изменении коэффициентов
                // или каждые 100 мс.
                long now = System.nanoTime();

                if (!hasVoltageSample
                        || gainsChanged
                        || now - lastVoltageUpdate >= VOLTAGE_UPDATE_NS) {

                    lastVoltageUpdate = now;
                    hasVoltageSample = true;

                    voltage = battery.getVoltage();

                    // Проверка корректности показаний.
                    // Это не оценка состояния батареи.
                    voltageValid = voltage >= 6.0 && voltage <= 18.0;

                    if (voltageValid) {
                        double correctedF =
                                gains[3] * REFERENCE_VOLTAGE / voltage;

                        outtake.setPIDF(
                                gains[0],
                                gains[1],
                                gains[2],
                                correctedF
                        );

                        appliedF = correctedF;
                    } else {
                        appliedF = Double.NaN;
                    }
                }

                // При ошибке датчика останавливаем flywheel.
                // После восстановления нужно снова нажать X.
                if (!voltageValid) {
                    running = false;
                }

                int commandedRPM = running ? targetRPM : 0;

                if (commandedRPM > 0) {
                    outtake.setVelocityRPM(commandedRPM);
                } else {
                    outtake.stop();
                }

                double rpm1 = outtake.getRPM1();
                double rpm2 = outtake.getRPM2();
                double averageRPM = (rpm1 + rpm2) / 2.0;

                telemetry.addData(
                        "Status",
                        !voltageValid
                                ? "VOLTAGE SENSOR ERROR"
                                : commandedRPM > 0
                                ? "RUNNING"
                                : "STOPPED"
                );

                telemetry.addData(
                        "Battery / reference V",
                        "%.2f / %.2f",
                        voltage,
                        REFERENCE_VOLTAGE
                );

                telemetry.addData(
                        "Base F / Applied F",
                        "%.5f / %.5f",
                        gains[3],
                        appliedF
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
                        "A increase | B decrease | Y change step"
                );
                telemetry.addLine(
                        "Triggers: intake | Save BASE gains + reference V"
                );

                telemetry.update();
                idle();
            }

        } finally {
            try {
                outtake.stop();
            } finally {
                if (intake != null) {
                    intake.setPower(0);
                }
            }
        }
    }

    private void controlIntake() {
        double intakePower = 0;

        if (gamepad1.right_trigger > 0.1) {
            intakePower = gamepad1.right_trigger;

        } else if (gamepad1.left_trigger > 0.1) {
            intakePower = -gamepad1.left_trigger;
        }

        intake.setPower(intakePower * 0.9);
    }
}