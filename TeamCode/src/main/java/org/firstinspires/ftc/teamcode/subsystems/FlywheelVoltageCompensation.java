package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Compensates the feedforward of the hub's built-in velocity PIDF. */
public final class FlywheelVoltageCompensation {
    private static final long UPDATE_NS = 50_000_000L; // 20 Hz; PID runs on the hub.
    private final VoltageSensor sensor;
    private final double referenceVoltage;
    private final DcMotorEx[] motors;
    private long lastUpdateNs;
    private boolean sampled;
    private boolean voltageValid;
    private double voltage = Double.NaN;
    private double appliedF = Double.NaN;
    private double lastP = Double.NaN, lastI, lastD, lastBaseF;

    public FlywheelVoltageCompensation(VoltageSensor sensor,
                                       double referenceVoltage,
                                       DcMotorEx... motors) {
        if (sensor == null || !validVoltage(referenceVoltage)
                || motors == null || motors.length == 0) {
            throw new IllegalArgumentException("Sensor, reference voltage and motors required");
        }
        for (DcMotorEx motor : motors) {
            if (motor == null) throw new IllegalArgumentException("Null motor");
        }
        this.sensor = sensor;
        this.referenceVoltage = referenceVoltage;
        this.motors = motors.clone();
    }

    public void update(double p, double i, double d, double baseF) {
        if (!validGain(p) || !validGain(i) || !validGain(d) || !validGain(baseF)) {
            throw new IllegalArgumentException("PIDF must be finite and nonnegative");
        }
        boolean gainsChanged = p != lastP || i != lastI
                || d != lastD || baseF != lastBaseF;
        long now = System.nanoTime();
        if (sampled && !gainsChanged && now - lastUpdateNs < UPDATE_NS) return;
        lastUpdateNs = now;
        sampled = true;
        lastP = p;
        lastI = i;
        lastD = d;
        lastBaseF = baseF;

        boolean wasValid = voltageValid;
        voltage = sensor.getVoltage();
        voltageValid = validVoltage(voltage);
        if (!voltageValid) {
            appliedF = Double.NaN;
            return; // The caller must stop the flywheel when voltage is invalid.
        }

        double correctedF = baseF * (referenceVoltage / voltage);
        if (!Double.isFinite(correctedF)) {
            throw new IllegalArgumentException("Compensated F overflow");
        }
        if (gainsChanged || !wasValid || Math.abs(correctedF - appliedF) >= 0.001) {
            for (DcMotorEx motor : motors) {
                motor.setVelocityPIDFCoefficients(p, i, d, correctedF);
            }
            appliedF = correctedF;
        }
    }

    public double getVoltage() { return voltage; }
    public double getAppliedF() { return appliedF; }
    public boolean isVoltageValid() { return voltageValid; }
    public double getPowerScale() {
        return voltageValid ? referenceVoltage / voltage : 0.0;
    }

    private static boolean validVoltage(double value) {
        // Plausibility bounds only, NOT recommended battery operating limits.
        return Double.isFinite(value) && value >= 6.0 && value <= 18.0;
    }

    private static boolean validGain(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }
}
