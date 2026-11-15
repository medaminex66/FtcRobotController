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
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FLwheel");
        c.frontRightName.set("FRwheel");
        c.backLeftName.set("BLwheel");
        c.backRightName.set("BRwheel");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(0.3626005668339767);
        c.yPodOffset.set(-1.2448532374825065);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5360823878466129);
                Controller secondaryTranslationalForward = Controller.proportional(0.1980681179241042);
                Controller primaryTranslationalLateral = Controller.proportional(0.5441572889685824);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20105157812334018);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01712931066083411));
                c.brake.set(Controller.proportionalFeedforward(0.014559914061708994));

                c.headingFeedback.set(Controller.proportional(4.021715904619403));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05523379995487224, 0.006675533143365867));

                c.linearBrakeCoefficients.set(Matrix.diag(0.042613152204654746, 0.08731337412983531));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002716982163330063, 0.001452946627718838));

                c.maxAchievableForwardVelocity.set(54.02458224906087);
                c.maxAchievableStrafeVelocity.set(51.490445066759705);
                c.naturalForwardDeceleration.set(65.04828454200174);
                c.naturalStrafeDeceleration.set(155.89767868388722);
            }
    );
    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
