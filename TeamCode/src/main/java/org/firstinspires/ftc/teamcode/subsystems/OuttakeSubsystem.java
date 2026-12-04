package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;

public class OuttakeSubsystem {

    public static final double REFERENCE_VOLTAGE = 12.0;
    public static final String VOLTAGE_SENSOR_NAME = "Control Hub";

    public static final double DEFAULT_P = 41.5;
    public static final double DEFAULT_I = 0.0;
    public static final double DEFAULT_D = 0.0;
    public static final double DEFAULT_F = 14.8;
    public static final int DEFAULT_RPM = 3250;

    // Обороты мотора; 28 импульсов энкодера на оборот.
    public static final double TICKS_PER_REV = 28.0;

    public static final double READY_ERROR_RPM = 100.0;
    private static final long READY_DWELL_NS = 120_000_000L;
    private static final double SHOOTER_POWER_SCALE = 0.9;

    private final DcMotorEx motor1;
    private final DcMotorEx motor2;
    private final FlywheelVoltageCompensation compensation;

    private double p = DEFAULT_P;
    private double i = DEFAULT_I;
    private double d = DEFAULT_D;
    private double f = DEFAULT_F;

    private double targetRPM;
    private double rpm1;
    private double rpm2;

    private double peakRPM1;
    private double peakRPM2;
    private double minRunVoltage = Double.NaN;

    private long readySinceNs;
    private boolean inSpeedBand;
    private boolean ready;

    public OuttakeSubsystem(HardwareMap hardwareMap) {
        motor1 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor1"
        );
        motor2 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor2"
        );


        motor1.setDirection(DcMotor.Direction.REVERSE);
        motor2.setDirection(DcMotor.Direction.FORWARD);

        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        motor1.setPower(0);
        motor2.setPower(0);

        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        VoltageSensor sensor = hardwareMap.get(
                VoltageSensor.class, VOLTAGE_SENSOR_NAME
        );

        compensation = new FlywheelVoltageCompensation(
                sensor,
                REFERENCE_VOLTAGE,
                motor1,
                motor2
        );

        setVelocityRPM(0);
    }

    // Вызывать каждый цикл, в том числе с 0 при выключении.
    public void setVelocityRPM(double rpm) {
        if (!Double.isFinite(rpm) || rpm < 0) {
            throw new IllegalArgumentException(
                    "RPM must be finite and nonnegative"
            );
        }

        compensation.update(p, i, d, f);

        double commandedRPM = compensation.isVoltageValid()
                ? rpm
                : 0.0;

        if (commandedRPM != targetRPM) {
            resetReady();

            if (commandedRPM > 0) {
                peakRPM1 = 0;
                peakRPM2 = 0;
                minRunVoltage = compensation.getVoltage();
            }
        }

        targetRPM = commandedRPM;

        motor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Целевые RPM не умножаются на компенсацию напряжения.
        double ticksPerSecond =
                targetRPM * TICKS_PER_REV / 60.0;

        motor1.setVelocity(ticksPerSecond);
        motor2.setVelocity(ticksPerSecond);

        rpm1 = motor1.getVelocity() * 60.0 / TICKS_PER_REV;
        rpm2 = motor2.getVelocity() * 60.0 / TICKS_PER_REV;

        if (targetRPM > 0) {
            if (Double.isFinite(rpm1)) {
                peakRPM1 = Math.max(peakRPM1, rpm1);
            }

            if (Double.isFinite(rpm2)) {
                peakRPM2 = Math.max(peakRPM2, rpm2);
            }

            minRunVoltage = Math.min(
                    minRunVoltage,
                    compensation.getVoltage()
            );
        }

        updateReady();
    }

    // Передавать базовый F; компенсация применяется отдельно.
    public void setPIDF(
            double p,
            double i,
            double d,
            double baseF
    ) {
        compensation.update(p, i, d, baseF);

        if (this.p != p
                || this.i != i
                || this.d != d
                || this.f != baseF) {
            resetReady();
        }

        this.p = p;
        this.i = i;
        this.d = d;
        this.f = baseF;
    }

    private void updateReady() {
        boolean withinTolerance =
                targetRPM > 0
                        && compensation.isVoltageValid()
                        && Math.abs(rpm1 - targetRPM)
                        <= READY_ERROR_RPM
                        && Math.abs(rpm2 - targetRPM)
                        <= READY_ERROR_RPM;

        if (!withinTolerance) {
            resetReady();
            return;
        }

        long now = System.nanoTime();

        if (!inSpeedBand) {
            readySinceNs = now;
            inSpeedBand = true;
        }

        ready = now - readySinceNs >= READY_DWELL_NS;
    }

    private void resetReady() {
        inSpeedBand = false;
        ready = false;
    }

    // Для совместимости со старым кодом.
    // Выданные TeleOp и тюнер используют setVelocityRPM().
    public void setPower(double power) {
        if (!Double.isFinite(power)) {
            throw new IllegalArgumentException("Invalid power");
        }

        targetRPM = 0;
        resetReady();

        double scaled = Math.max(
                -1.0,
                Math.min(1.0, power * SHOOTER_POWER_SCALE)
        );

        motor1.setPower(scaled);
        motor2.setPower(scaled);
    }

    public void stop() {
        targetRPM = 0;
        resetReady();

        motor1.setVelocity(0);
        motor2.setVelocity(0);
    }

    // Только статус: не блокирует непрерывную подачу.
    public boolean isReady() {
        return ready;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData(
                "Voltage / reference",
                "%.2f / %.2f V",
                getBatteryVoltage(),
                REFERENCE_VOLTAGE
        );

        telemetry.addData(
                "Shooter target RPM",
                "%.0f",
                targetRPM
        );

        telemetry.addData(
                "Shooter RPM 1 / 2",
                "%.0f / %.0f",
                rpm1,
                rpm2
        );

        telemetry.addData(
                "Shooter error 1 / 2",
                "%.0f / %.0f",
                targetRPM - rpm1,
                targetRPM - rpm2
        );

        telemetry.addData(
                "BASE P / I / D / F",
                "%.4f / %.4f / %.4f / %.4f",
                p, i, d, f
        );

        telemetry.addData(
                "F base / requested / applied",
                "%.4f / %.4f / %.4f",
                f,
                compensation.getRequestedF(),
                getAppliedF()
        );

        telemetry.addData(
                "Peak RPM 1 / 2 (last run)",
                "%.0f / %.0f",
                peakRPM1,
                peakRPM2
        );

        telemetry.addData(
                "Minimum voltage (last run)",
                "%.2f V",
                minRunVoltage
        );

        telemetry.addData(
                "Shooter status",
                !isVoltageValid()
                        ? "VOLTAGE SENSOR ERROR"
                        : targetRPM == 0
                        ? "OFF"
                        : ready
                        ? "AT SPEED"
                        : "RECOVERING RPM"
        );
    }

    public boolean isVoltageValid() {
        return compensation.isVoltageValid();
    }

    public double getBatteryVoltage() {
        return compensation.getVoltage();
    }

    public double getVoltageScale() {
        return compensation.getPowerScale();
    }

    public double getAppliedF() {
        return compensation.getAppliedF();
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public double getRPM1() {
        return rpm1;
    }

    public double getRPM2() {
        return rpm2;
    }

    public double getAverageRPM() {
        return (rpm1 + rpm2) / 2.0;
    }

    public double getTargetP() {
        return p;
    }

    public double getTargetI() {
        return i;
    }

    public double getTargetD() {
        return d;
    }

    public double getTargetF() {
        return f;
    }
}