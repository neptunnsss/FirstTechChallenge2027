package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Voltage feedforward with slow upward correction and immediate downward correction. */
public final class FlywheelVoltageCompensation {
    private static final long UPDATE_NS = 50_000_000L;

    // Starting limit for robot testing, not a universally tuned value.
    // With BASE F=13.8: at most +0.1725 F per normal 50 ms update.
    private static final double SCALE_RISE_PER_SECOND = 0.25;
    private static final double MAX_RAMP_DT_SECONDS = 0.10;

    private final VoltageSensor sensor;
    private final double referenceVoltage;
    private final DcMotorEx[] motors;
    private long lastUpdateNs;
    private boolean sampled;
    private boolean voltageValid;
    private double voltage = Double.NaN;
    private double feedforwardScale = Double.NaN;
    private double requestedF = Double.NaN;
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
        updateAtTime(p, i, d, baseF, System.nanoTime());
    }

    // Separate clock argument permits deterministic tests without sleeping.
    private void updateAtTime(double p, double i, double d, double baseF, long now) {
        if (!validGain(p) || !validGain(i) || !validGain(d) || !validGain(baseF)) {
            throw new IllegalArgumentException("PIDF must be finite and nonnegative");
        }
        boolean gainsChanged = p != lastP || i != lastI
                || d != lastD || baseF != lastBaseF;
        if (sampled && !gainsChanged && now - lastUpdateNs < UPDATE_NS) return;

        double dt = sampled
                ? Math.max(0.0, Math.min(MAX_RAMP_DT_SECONDS, (now - lastUpdateNs) * 1e-9))
                : 0.0;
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
            feedforwardScale = Double.NaN;
            requestedF = Double.NaN;
            appliedF = Double.NaN;
            return; // OuttakeSubsystem stops the motors on this fault.
        }

        double rawScale = referenceVoltage / voltage;
        requestedF = baseF * rawScale;
        if (!Double.isFinite(requestedF)) {
            throw new IllegalArgumentException("Compensated F overflow");
        }

        if (!wasValid || !Double.isFinite(feedforwardScale)) {
            // First valid reading establishes the baseline; no ramp from zero.
            feedforwardScale = rawScale;
        } else if (rawScale <= feedforwardScale) {
            // Voltage has recovered: do not retain an unnecessarily high F.
            feedforwardScale = rawScale;
        } else {
            // Voltage fell: limit the rise instead of jumping to requestedF.
            feedforwardScale = Math.min(rawScale,
                    feedforwardScale + SCALE_RISE_PER_SECOND * dt);
        }

        double correctedF = baseF * feedforwardScale;
        // Always send a decrease, even a small one, on a voltage rebound.
        if (gainsChanged || !wasValid || !Double.isFinite(appliedF)
                || correctedF < appliedF || correctedF - appliedF >= 0.001) {
            for (DcMotorEx motor : motors) {
                motor.setVelocityPIDFCoefficients(p, i, d, correctedF);
            }
            appliedF = correctedF;
        }
    }

    public double getVoltage() { return voltage; }
    public double getRequestedF() { return requestedF; }
    public double getAppliedF() { return appliedF; }
    public boolean isVoltageValid() { return voltageValid; }

    // Drive compensation uses RAW voltage, not the slower flywheel correction.
    public double getPowerScale() {
        return voltageValid ? referenceVoltage / voltage : 0.0;
    }

    private static boolean validVoltage(double value) {
        // Plausibility check, not recommended battery operating limits.
        return Double.isFinite(value) && value >= 6.0 && value <= 18.0;
    }

    private static boolean validGain(double value) {
        return Double.isFinite(value) && value >= 0.0;
    }
}
