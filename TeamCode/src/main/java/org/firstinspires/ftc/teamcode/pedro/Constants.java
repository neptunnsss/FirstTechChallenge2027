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
        c.xPodOffset.set(-4.073114169864204);
        c.yPodOffset.set(-4.274714011845626);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.29104629348938277);
                Controller secondaryTranslationalForward = Controller.proportional(0.10753382854413567);
                Controller primaryTranslationalLateral = Controller.proportional(0.4052650070647735);
                Controller secondaryTranslationalLateral = Controller.proportional(0.14973459123000668);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.017381178316052275));
                c.brake.set(Controller.proportionalFeedforward(0.014774001568644434));

                c.headingFeedback.set(Controller.proportional(4.7087038811178985));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04397527992270645, 0.008729132827271889));

                c.linearBrakeCoefficients.set(Matrix.diag(0.07733519570842143, 0.06921132022661801));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0013940722523859842, 0.0011282801184043635));

                c.maxAchievableForwardVelocity.set(58.776383127282045);
                c.maxAchievableStrafeVelocity.set(47.36104924702893);
                c.naturalForwardDeceleration.set(32.11980502131661);
                c.naturalStrafeDeceleration.set(63.96008807182012);
            }
    );
}