package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

public class Constants {
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FleftMotor");
        c.frontRightName.set("FrightMotor");
        c.backLeftName.set("BleftMotor");
        c.backRightName.set("BrightMotor");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-4.941636633685255);
        c.yPodOffset.set(-3.9007412167046014);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.299827988810317);
                Controller secondaryTranslationalForward = Controller.proportional(0.11077843031400027);
                Controller primaryTranslationalLateral = Controller.proportional(0.36358793097833614);
                Controller secondaryTranslationalLateral = Controller.proportional(0.13433602524805116);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016791815798448826));
                c.brake.set(Controller.proportionalFeedforward(0.014273043428681501));

                c.headingFeedback.set(Controller.proportional(4.301092067405627));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.041977030419330374, 0.008293578001979307));

                c.linearBrakeCoefficients.set(Matrix.diag(0.1282689623732375, 0.07493663505795842));
                c.quadraticBrakeCoefficients.set(Matrix.diag(-2.2503984382287245E-4, 0.0010325652283323281));

                c.maxAchievableForwardVelocity.set(61.36553432497307);
                c.maxAchievableStrafeVelocity.set(48.13829431352261);
                c.naturalForwardDeceleration.set(31.245778387404936);
                c.naturalStrafeDeceleration.set(68.85352755979596);
            }
    );
}