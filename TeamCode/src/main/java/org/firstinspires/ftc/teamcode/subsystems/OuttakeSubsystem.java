
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@SuppressWarnings("unused")
public class OuttakeSubsystem {

    private final DcMotorEx outtakeMotor1;
    private final DcMotorEx outtakeMotor2;

    // Change this according to your motor and gearing.
    private static final double TICKS_PER_REV = 28.0;

    private double p = 0;
    private double i = 0;
    private double d = 0;
    private double f = 0;

    public OuttakeSubsystem(HardwareMap hardwareMap) {

        outtakeMotor1 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor1");

        outtakeMotor2 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor2");

        outtakeMotor1.setDirection(DcMotor.Direction.REVERSE);
        outtakeMotor2.setDirection(DcMotor.Direction.FORWARD);

        outtakeMotor1.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        outtakeMotor2.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        outtakeMotor1.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        outtakeMotor2.setMode(
                DcMotor.RunMode.RUN_USING_ENCODER);

        // Read existing PIDF values from the first motor.
        PIDFCoefficients coefficients =
                outtakeMotor1.getPIDFCoefficients(
                        DcMotor.RunMode.RUN_USING_ENCODER);

        p = coefficients.p;
        i = coefficients.i;
        d = coefficients.d;
        f = coefficients.f;

        setPIDF(p, i, d, f);
    }

    // Set both flywheel motors to the same velocity.
    public void setVelocityRPM(double rpm) {

        double ticksPerSecond =
                rpm * TICKS_PER_REV / 60.0;

        outtakeMotor1.setVelocity(ticksPerSecond);
        outtakeMotor2.setVelocity(ticksPerSecond);
    }

    // Open-loop power control.
    public void setPower(double power) {
        outtakeMotor1.setPower(power);
        outtakeMotor2.setPower(power);
    }

    // Apply PIDF to both motor controllers.
    public void setPIDF(double p, double i, double d, double f) {

        this.p = p;
        this.i = i;
        this.d = d;
        this.f = f;

        outtakeMotor1.setVelocityPIDFCoefficients(p, i, d, f);
        outtakeMotor2.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public double getRPM1() {
        return outtakeMotor1.getVelocity() * 60.0
                / TICKS_PER_REV;
    }

    public double getRPM2() {
        return outtakeMotor2.getVelocity() * 60.0
                / TICKS_PER_REV;
    }

    public double getAverageRPM() {
        return (getRPM1() + getRPM2()) / 2.0;
    }

    public double getTargetP() { return p; }
    public double getTargetI() { return i; }
    public double getTargetD() { return d; }
    public double getTargetF() { return f; }

    public void stop() {
        outtakeMotor1.setVelocity(0);
        outtakeMotor2.setVelocity(0);
    }
}
