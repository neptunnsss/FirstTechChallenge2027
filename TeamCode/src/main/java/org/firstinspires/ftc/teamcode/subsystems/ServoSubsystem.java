package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class ServoSubsystem {

    Servo servo;
    Servo servoflower;
    public ServoSubsystem(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "servo name");
        servoflower = hardwareMap.get(Servo.class, "flower");

    }
    public void setServoPosition(double position) {
        servo.setPosition(position);
    }
    public void setServoflowerPosition(double position) {
        servoflower.setPosition(position);
    }


}
