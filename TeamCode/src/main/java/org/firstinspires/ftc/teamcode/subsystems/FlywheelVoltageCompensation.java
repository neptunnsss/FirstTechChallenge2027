package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Feedforward voltage compensation for the FTC SDK's built-in velocity PIDF.
 * Call update(P, I, D, F_BASE) from every OpMode loop, including while tuning.
 * F_BASE must always be the unmodified tuning value at referenceVoltage.
 * This class does not command motor velocity, direction, or feeder servos.
 * Use one instance per hub / group of motors sharing the same tuning.
 */
public final class FlywheelVoltageCompensation {
    private static final long UPDATE_NS = 100_000_000L;
    private final VoltageSensor sensor;
    private final DcMotorEx[] motors;
    private final double referenceVoltage;
    private long lastUpdateNs;
    private boolean sampled;
    private double voltage = Double.NaN;
    private double appliedF = Double.NaN;
    private boolean voltageValid;

    public FlywheelVoltageCompensation(VoltageSensor sensor,
                                       double referenceVoltage,
                                       DcMotorEx... motors) {
        if (sensor == null || motors == null || motors.length == 0
                || !validVoltage(referenceVoltage)) {
            throw new IllegalArgumentException("Supply a sensor, reference voltage and motors");
        }
        for (DcMotorEx motor : motors) {
            if (motor == null) throw new IllegalArgumentException("Null motor");
        }
        this.sensor = sensor;
        this.referenceVoltage = referenceVoltage;
        this.motors = motors.clone();
        for (DcMotorEx motor : this.motors) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }

    public void update(double p, double i, double d, double baseF) {
        if (!validGain(p) || !validGain(i) || !validGain(d) || !validGain(baseF)) {
            throw new IllegalArgumentException("PIDF gains must be finite and nonnegative");
        }
        long now = System.nanoTime();
        if (sampled && now - lastUpdateNs < UPDATE_NS) return;
        sampled = true;
        lastUpdateNs = now;

        voltage = sensor.getVoltage();
        voltageValid = validVoltage(voltage);
        // Keep the last coefficients on an invalid reading; expose the fault.
        // Before the first valid update, the hub's previous coefficients remain.
        if (!voltageValid) return;

        double compensatedF = baseF * referenceVoltage / voltage;
        if (Double.isInfinite(compensatedF)) {
            throw new IllegalArgumentException("Compensated F overflow");
        }
        for (DcMotorEx motor : motors) {
            motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(p, i, d, compensatedF));
        }
        appliedF = compensatedF;
    }

    public double getVoltage() { return voltage; }
    public double getAppliedF() { return appliedF; }
    public boolean isVoltageValid() { return voltageValid; }

    private static boolean validVoltage(double value) {
        // Sanity bounds, not a battery health threshold; NaN also fails.
        return value >= 6.0 && value <= 18.0;
    }

    private static boolean validGain(double value) {
        return value >= 0.0 && !Double.isInfinite(value);
    }
}
