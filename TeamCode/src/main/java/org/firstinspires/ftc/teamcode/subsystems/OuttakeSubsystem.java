package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@SuppressWarnings("unused")
public class OuttakeSubsystem {
    private static final double TICKS_PER_REV = 28.0;
    private static final double SHOOTER_POWER_SCALE = 0.9;

    private final DcMotorEx outtakeMotor1;
    private final DcMotorEx outtakeMotor2;
    private double p, i, d, f;

    public OuttakeSubsystem(HardwareMap hardwareMap) {
        outtakeMotor1 = hardwareMap.get(DcMotorEx.class, "OuttakeMotor1");
        outtakeMotor2 = hardwareMap.get(DcMotorEx.class, "OuttakeMotor2");

        outtakeMotor1.setDirection(DcMotor.Direction.REVERSE);
        outtakeMotor2.setDirection(DcMotor.Direction.FORWARD);
        outtakeMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeMotor1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeMotor2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        PIDFCoefficients coefficients =
                outtakeMotor1.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        setPIDF(coefficients.p, coefficients.i, coefficients.d, coefficients.f);
    }

    public void setPower(double power) {
        double scaledPower = power * SHOOTER_POWER_SCALE;
        outtakeMotor1.setPower(scaledPower);
        outtakeMotor2.setPower(scaledPower);
    }

    public void setVelocityRPM(double rpm) {
        double ticksPerSecond = rpm * TICKS_PER_REV / 30.0;
        outtakeMotor1.setVelocity(ticksPerSecond);
        outtakeMotor2.setVelocity(ticksPerSecond);
    }

    public void setPIDF(double p, double i, double d, double f) {
        this.p = p;
        this.i = i;
        this.d = d;
        this.f = f;
        outtakeMotor1.setVelocityPIDFCoefficients(p, i, d, f);
        outtakeMotor2.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public double getRPM1() {
        return outtakeMotor1.getVelocity() * 60.0 / TICKS_PER_REV;
    }

    public double getRPM2() {
        return outtakeMotor2.getVelocity() * 60.0 / TICKS_PER_REV;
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
