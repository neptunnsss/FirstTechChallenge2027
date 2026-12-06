package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;

@TeleOp(name = "PinpointCentricTeleOp", group = "TeleOp")
public class PinpointCentricTeleOp extends LinearOpMode {

    private static final double DRIVE_SPEED = 1;
    private static final double FLOWER_OPEN = 0.80;
    private static final double FLOWER_CLOSED = 0.1;
    private static final double STOPPER_OPEN = 0.2;
    private static final double STOPPER_CLOSED = 0.6;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private Servo flower;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;
    private GoBildaPinpointDriver pinpoint;
    private Servo stopper;

    private final ElapsedTime runtime = new ElapsedTime();

    private double fieldHeadingOffset;
    private boolean fieldHeadingInitialized;
    private boolean isFieldCentric = true;
    private boolean driveLimited;
    private boolean endgameRumbled;
    private boolean matchEndRumbled;

    @Override
    public void runOpMode() {
        try {
            initializeHardware();

            telemetry.setMsTransmissionInterval(50);
            telemetry.addLine("A: field/robot centric | X: reset field heading");
            telemetry.addLine("Hold RB: shooter | Triggers: intake | Y: flower closed");
            telemetry.addLine("Continuous feed: no RPM gate and no automatic pauses");
            telemetry.addData("Target RPM", OuttakeSubsystem.DEFAULT_RPM);
            telemetry.update();

            waitForStart();

            if (isStopRequested()) {
                return;
            }

            runtime.reset();

            Gamepad previous = new Gamepad();
            Gamepad current = new Gamepad();

            current.copy(gamepad1);

            while (opModeIsActive()) {
                Gamepad swap = previous;
                previous = current;
                current = swap;

                current.copy(gamepad1);

                // PIDF и компенсация полностью внутри OuttakeSubsystem.
                outtake.setVelocityRPM(
                        current.right_bumper
                                ? OuttakeSubsystem.DEFAULT_RPM
                                : 0
                );

                // Непрерывная подача: не зависит от RPM или isReady().
                double intakePower =
                        current.right_trigger > 0.1
                                ? current.right_trigger
                                : current.left_trigger > 0.1
                                ? -current.left_trigger
                                : 0;

                intake.setPower(intakePower * 0.9);
                controlStopper();
                controlFlower();
                pinpoint.update();

                double heading = pinpoint.getHeading(AngleUnit.RADIANS);

                boolean headingReady =
                        pinpoint.getDeviceStatus()
                                == GoBildaPinpointDriver.DeviceStatus.READY
                                && Double.isFinite(heading);

                if (headingReady
                        && (!fieldHeadingInitialized
                        || (current.x && !previous.x))) {
                    fieldHeadingOffset = heading;
                    fieldHeadingInitialized = true;
                }

                if (current.a && !previous.a) {
                    isFieldCentric = !isFieldCentric;
                }

                boolean useFieldCentric =
                        isFieldCentric
                                && headingReady
                                && fieldHeadingInitialized;

                controlDrive(
                        current,
                        useFieldCentric,
                        heading - fieldHeadingOffset
                );



                handleMatchTimer();

                telemetry.addData(
                        "Drive",
                        useFieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC"
                );

                telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());

                telemetry.addData(
                        "Heading",
                        "%.1f deg",
                        Math.toDegrees(heading)
                );

                telemetry.addData("Time", "%.1f s", runtime.seconds());

                telemetry.addData(
                        "Drive voltage scale",
                        "x%.3f",
                        outtake.getVoltageScale()
                );

                telemetry.addData(
                        "Drive limit",
                        !outtake.isVoltageValid()
                                ? "VOLTAGE SENSOR ERROR"
                                : driveLimited
                                ? "100% OUTPUT"
                                : "OK"
                );

                telemetry.addData(
                        "Intake command",
                        "%.2f",
                        intakePower * 0.9
                );

                outtake.addTelemetry(telemetry);
                telemetry.update();

                idle();
            }
        } finally {
            try {
                stopDrive();
            } finally {
                try {
                    if (outtake != null) {
                        outtake.stop();
                    }
                } finally {
                    if (intake != null) {
                        intake.setPower(0);
                    }
                }
            }
        }
    }

    private void initializeHardware() {
        flower = hardwareMap.get(Servo.class, "flowerservo");
        flower.setPosition(FLOWER_OPEN);
        stopper =hardwareMap.get(Servo.class, "stopper");
        stopper.setPosition(STOPPER_CLOSED);
        frontLeft = hardwareMap.get(DcMotor.class, "FleftMotor");
        frontRight = hardwareMap.get(DcMotor.class, "FrightMotor");
        backLeft = hardwareMap.get(DcMotor.class, "BleftMotor");
        backRight = hardwareMap.get(DcMotor.class, "BrightMotor");

        frontLeft.setDirection(DcMotor.Direction.REVERSE);
        frontRight.setDirection(DcMotor.Direction.FORWARD);
        backLeft.setDirection(DcMotor.Direction.FORWARD);
        backRight.setDirection(DcMotor.Direction.FORWARD);

        DcMotor[] motors = {
                frontLeft,
                frontRight,
                backLeft,
                backRight
        };

        for (DcMotor motor : motors) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        intake = new IntakeSubsystem(hardwareMap);
        intake.setPower(0);

        outtake = new OuttakeSubsystem(hardwareMap);

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class,
                "pinpoint"
        );
    }

    private void controlDrive(
            Gamepad gamepad,
            boolean fieldCentric,
            double heading
    ) {
        double y = -gamepad.left_stick_y;
        double x = gamepad.left_stick_x;
        double turn = gamepad.right_stick_x;

        driveLimited = false;

        boolean sticksCentered =
                Math.abs(x) < 0.05
                        && Math.abs(y) < 0.05
                        && Math.abs(turn) < 0.05;

        if (!outtake.isVoltageValid() || sticksCentered) {
            stopDrive();
            return;
        }

        if (fieldCentric) {
            double rotX =
                    x * Math.cos(-heading)
                            - y * Math.sin(-heading);

            double rotY =
                    x * Math.sin(-heading)
                            + y * Math.cos(-heading);

            x = rotX;
            y = rotY;
        }

        double fl = y + x + turn;
        double bl = y - x + turn;
        double fr = y - x - turn;
        double br = y + x - turn;

        double mixingMax = Math.max(
                1.0,
                maxAbs(fl, bl, fr, br)
        );

        double scale =
                DRIVE_SPEED
                        * outtake.getVoltageScale()
                        / mixingMax;

        fl *= scale;
        bl *= scale;
        fr *= scale;
        br *= scale;

        double saturation = Math.max(
                1.0,
                maxAbs(fl, bl, fr, br)
        );

        driveLimited = saturation > 1.0;

        frontLeft.setPower(fl / saturation);
        backLeft.setPower(bl / saturation);
        frontRight.setPower(fr / saturation);
        backRight.setPower(br / saturation);
    }

    private static double maxAbs(
            double a,
            double b,
            double c,
            double d
    ) {
        return Math.max(
                Math.max(Math.abs(a), Math.abs(b)),
                Math.max(Math.abs(c), Math.abs(d))
        );
    }

    private void stopDrive() {
        if (frontLeft != null) {
            frontLeft.setPower(0);
        }

        if (frontRight != null) {
            frontRight.setPower(0);
        }

        if (backLeft != null) {
            backLeft.setPower(0);
        }

        if (backRight != null) {
            backRight.setPower(0);
        }
    }
    private void controlStopper() {
        if(gamepad1.b){
            stopper.setPosition(0);
        }
        else{
            stopper.setPosition(1);
        }
    }
    private void controlFlower(){
        if(gamepad1.y){
            flower.setPosition(FLOWER_CLOSED);
        }
        else{
            flower.setPosition(FLOWER_OPEN);
        }
    }

    private void handleMatchTimer() {
        if (runtime.seconds() >= 90 && !endgameRumbled) {
            gamepad1.rumble(500);
            gamepad2.rumble(500);
            endgameRumbled = true;
        }

        if (runtime.seconds() >= 110 && !matchEndRumbled) {
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
            matchEndRumbled = true;
        }
    }
}
