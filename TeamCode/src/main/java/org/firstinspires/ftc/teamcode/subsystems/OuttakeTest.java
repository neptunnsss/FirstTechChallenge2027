package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Outtake Test", group = "Test")
public class OuttakeTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotor outtakeMotor1 =
                hardwareMap.get(DcMotor.class, "OuttakeMotor1");

        DcMotor outtakeMotor2 =
                hardwareMap.get(DcMotor.class, "OuttakeMotor2");

        outtakeMotor1.setDirection(DcMotor.Direction.FORWARD);
        outtakeMotor2.setDirection(DcMotor.Direction.REVERSE);

        outtakeMotor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        outtakeMotor2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        outtakeMotor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeMotor2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        outtakeMotor1.setPower(0);
        outtakeMotor2.setPower(0);

        telemetry.addLine("Готово! Нажми START");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {
                double outtakePower = 0;

                if (gamepad1.right_bumper) {
                    outtakePower = 0.5;
                } else if (gamepad1.left_bumper) {
                    outtakePower = -0.9;
                }

                outtakeMotor1.setPower(outtakePower);
                outtakeMotor2.setPower(outtakePower);

                telemetry.addData("Мощность", outtakePower);
                telemetry.update();

                idle();
            }
        } finally {
            outtakeMotor1.setPower(0);
            outtakeMotor2.setPower(0);
        }
    }
}