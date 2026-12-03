package org.firstinspires.ftc.teamcode.teleops;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OuttakeSubsystem;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.teamcode.subsystems.FlywheelVoltageCompensation;

// TODO: 1. Интейк: возможно, понадобится добавить сервопривод (Servo) для опускания/поднятия самого интейка.
// TODO: 2. Шутер: для стабильной стрельбы лучше использовать PID-контроллер (RUN_USING_ENCODER и setVelocity) вместо обычной мощности (setPower).//
@TeleOp(name = "PinpointCentricTeleOp", group = "TeleOp")
public class PinpointCentricTeleOp extends LinearOpMode {
    private FlywheelVoltageCompensation voltageCompensation;

    private static final double P = 2.56;
    private static final double I = 0.0;
    private static final double D = 1.83;
    private static final double F_BASE = 5.5;

    private static final double REFERENCE_VOLTAGE = 12.50;


    // Need 2 correct angle
    private static final double STOPPER_CLOSED = 0.25 ;
    private static final double STOPPER_OPEN = 0.60;
    private static final double FLOWER_OPEN = 0.8;
    private static final double FLOWER_CLOSED = 0.2;
    private Servo stopper;
    private Servo flower;
    private DcMotor FleftMotor;
    private DcMotor FrightMotor;
    private DcMotor BleftMotor;
    private DcMotor BrightMotor;
    private IntakeSubsystem intake;
    private OuttakeSubsystem outtake;


    private GoBildaPinpointDriver pinpoint;
    private double fieldHeadingOffset;
    private boolean fieldHeadingInitialized;
    private final ElapsedTime runtime = new ElapsedTime();
//    private TurretNav turret;


    private boolean isFieldCentric = true;

    private boolean endgameRumbled = false;
    private boolean matchEndRumbled = false;
    @Override
    public void runOpMode() {
        telemetry.addData("Статус", "Инициализация...");
        telemetry.update();

        initializeHardware();
        //        turret = new TurretNav();
//        turret.init(hardwareMap);
//        turret.resetTimer();

        telemetry.addData("Статус", "Инициализация завершена");
        telemetry.addData("Управление", "Левый джойстик - движение относительно поля");
        telemetry.addData("Управление", "Правый джойстик X - поворот робота");
        telemetry.addData("Управление", "Кнопка A (Cross) - переключение Field/Driver Centric");
        telemetry.addData("Калибровка", "Нажмите OPTIONS для сброса севера (Field Centric)");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            voltageCompensation.update(P, I, D, F_BASE);
            pinpoint.update();
            double heading = pinpoint.getHeading(AngleUnit.RADIANS);
            boolean headingReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY
                    && Double.isFinite(heading);
            boolean resetFieldHeading = gamepad1.xWasPressed();
            if (headingReady && (!fieldHeadingInitialized || resetFieldHeading)) {
                fieldHeadingOffset = heading;
                fieldHeadingInitialized = true;
            }
            if (gamepad1.aWasPressed()){
                isFieldCentric = !isFieldCentric;
            }


            boolean useFieldCentric = isFieldCentric && headingReady;
            if (useFieldCentric) {
                controlDriveFieldCentric(heading - fieldHeadingOffset);
            } else {
                controlDriveRobotCentric();
            }

            controlflower();
            handleMatchTimer();
            controlStopper();
            displayTelemetry(useFieldCentric, heading);
            Intake();
            Outtake();
            //добавь turretnav только после тюнинга PD
//            turretNavingation();
        }
    }

    private void handleMatchTimer() {
        double time = runtime.seconds();

        if (time >= 90 && !endgameRumbled) {
            gamepad1.rumble(500);
            gamepad2.rumble(500);
            endgameRumbled = true;
        }

        if (time >= 110 && !matchEndRumbled) {
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
            matchEndRumbled = true;
        }
    }

    private void initializeHardware() {
        stopper = hardwareMap.get(Servo.class, "stopper");
        stopper.setPosition(STOPPER_CLOSED);
        flower = hardwareMap.get(Servo.class, "flowerservo");
        FleftMotor = hardwareMap.get(DcMotor.class, "FleftMotor");
        FrightMotor = hardwareMap.get(DcMotor.class, "FrightMotor");
        BleftMotor = hardwareMap.get(DcMotor.class, "BleftMotor");
        BrightMotor = hardwareMap.get(DcMotor.class, "BrightMotor");

        // Инициализация сабсистем
        intake = new IntakeSubsystem(hardwareMap);
        outtake = new OuttakeSubsystem(hardwareMap);
        VoltageSensor voltageSensor = hardwareMap.voltageSensor.iterator().next();

        DcMotorEx flywheel1 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor1"
        );

        DcMotorEx flywheel2 = hardwareMap.get(
                DcMotorEx.class, "OuttakeMotor2"
        );


        outtake.setPIDF(P,0,D,F_BASE);
        voltageCompensation = new FlywheelVoltageCompensation(
                voltageSensor,
                REFERENCE_VOLTAGE,
                flywheel1,
                flywheel2
        );
        // Имя должно совпадать с конфигурацией робота на Driver Station.
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        FleftMotor.setDirection(DcMotor.Direction.REVERSE);
        FrightMotor.setDirection(DcMotor.Direction.FORWARD);
        BleftMotor.setDirection(DcMotor.Direction.FORWARD);
        BrightMotor.setDirection(DcMotor.Direction.FORWARD);

        FleftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        FrightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BleftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        BrightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        FleftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        FrightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BleftMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        BrightMotor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        FleftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        FrightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BleftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        BrightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    private void controlDriveFieldCentric(double botHeading) {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x ;
        double rx = gamepad1.right_stick_x;

        if (Math.abs(x) < 0.05 && Math.abs(y) < 0.05 && Math.abs(rx) < 0.05) {
            FleftMotor.setPower(0);
            BleftMotor.setPower(0);
            FrightMotor.setPower(0);
            BrightMotor.setPower(0);
            return;
        }

        double speedMultiplier = 0.8;

        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        double FleftPower = ((rotY + rotX + rx)) * speedMultiplier;
        double BleftPower = ((rotY - rotX + rx)) * speedMultiplier;
        double FrightPower = ((rotY - rotX - rx)) * speedMultiplier;
        double BrightPower = ((rotY + rotX - rx) )* speedMultiplier;

        FleftMotor.setPower(FleftPower);
        BleftMotor.setPower(BleftPower);
        FrightMotor.setPower(FrightPower);
        BrightMotor.setPower(BrightPower);
    }

    private void controlDriveRobotCentric() {
        double y = -gamepad1.left_stick_y;
        double x = gamepad1.left_stick_x;
        double rx = gamepad1.right_stick_x;

        if (Math.abs(x) < 0.05 && Math.abs(y) < 0.05 && Math.abs(rx) < 0.05) {
            FleftMotor.setPower(0);
            BleftMotor.setPower(0);
            FrightMotor.setPower(0);
            BrightMotor.setPower(0);
            return;
        }

        double speedMultiplier = 0.8;

        double FleftPower = ((y + x + rx)) * speedMultiplier;
        double BleftPower = ((y - x + rx)) * speedMultiplier;
        double FrightPower = ((y - x - rx)) * speedMultiplier;
        double BrightPower = ((y + x - rx)) * speedMultiplier;

        FleftMotor.setPower(FleftPower);
        BleftMotor.setPower(BleftPower);
        FrightMotor.setPower(FrightPower);
        BrightMotor.setPower(BrightPower);
    }

    private void displayTelemetry(boolean useFieldCentric, double heading) {
        telemetry.addData("Статус", "Робот активен");
        telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
        telemetry.addData("Pinpoint heading", "%.1f°", Math.toDegrees(heading));
        telemetry.addData("Время работы", "%.1f сек", runtime.seconds());
        telemetry.addData("Режим езды", useFieldCentric ? "FIELD CENTRIC" : "ROBOT CENTRIC");
        telemetry.addData("", "");

        telemetry.addData("Левый джойстик", "Y: %.2f", gamepad1.left_stick_y);
        telemetry.addData("Левый джойстик", "X: %.2f", gamepad1.left_stick_x);
        telemetry.addData("Правый джойстик", "X: %.2f", gamepad1.right_stick_x);
        telemetry.addData("Правый джойстик", "Y: %.2f", gamepad1.right_stick_y);

        telemetry.addData("","");
        telemetry.addData("FL мощность", "%.2f", FleftMotor.getPower());
        telemetry.addData("FR мощность", "%.2f", FrightMotor.getPower());
        telemetry.addData("BL мощность", "%.2f", BleftMotor.getPower());
        telemetry.addData("BR мощность", "%.2f", BrightMotor.getPower());
        telemetry.addData("Stopper (команда)", "%.2f", stopper.getPosition());

        telemetry.update();
    }

    private void Outtake() {
        double outTakePower = 0;
        if (gamepad1.right_bumper) {
            outTakePower = 3600;
        }
        outtake.setVelocityRPM(outTakePower);
    }
    private void controlStopper() {
        stopper.setPosition(gamepad1.b ? STOPPER_CLOSED : STOPPER_OPEN);
    }

    private void Intake() {
        // TODO: Подумать над тем, чтобы сделать включение интейка по одной кнопке (Toggle on/off)
        // TODO: Добавить управление сервоприводом для опускания интейка
        double intakePower = 0;
        if (gamepad1.right_trigger > 0.1) {
            intakePower = gamepad1.right_trigger;
        } else if (gamepad1.left_trigger > 0.1) {
            intakePower = -gamepad1.left_trigger;
        }
        intakePower = intakePower * 0.9;
        intake.setPower(intakePower);
    }
    private boolean flowerOpen = false;

    private void controlflower() {
        if (gamepad1.yWasPressed()) {
            flowerOpen = !flowerOpen;
        }

        flower.setPosition(
                flowerOpen ? FLOWER_OPEN : FLOWER_CLOSED
        );
    }
    //private void Flower(){
      //  double flowerPosition;
        //if (is_flower_open) {
          //  flowerPosition = 0.6;
            //is_flower_open = false;
        //}
        //else{
          //  flowerPosition = 0.2;
            //is_flower_open = true;
        //}
        //flower.setPosition(flowerPosition);
    //}
//    private void turretNavingation(){
//        //TODO: Подключи сюда AprilTagSubsystem
//        turret.update(id);
//    }
}
