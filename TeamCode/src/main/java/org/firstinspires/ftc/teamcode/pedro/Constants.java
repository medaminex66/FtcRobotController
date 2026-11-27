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
        // The robot's front is rotated 90° from the hardware names (TeleOp feeds the forward
        // stick into DriveSubsystem's "x"). This rotated mapping matches TeleOp — don't "fix" it.
        c.frontLeftName.set("FRwheel");
        c.frontRightName.set("BRwheel");
        c.backLeftName.set("FLwheel");
        c.backRightName.set("BLwheel");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(2.730100136103593);
        c.yPodOffset.set(-0.3909826654148853);
        // REVERSED: with FORWARD, pushing the robot forward made Pedro's pose go backward (2026-11-27 push test).
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.5497608613374952);
                Controller secondaryTranslationalForward = Controller.proportional(0.20312194838344216);
                Controller primaryTranslationalLateral = Controller.proportional(0.749892341629523);
                Controller secondaryTranslationalLateral = Controller.proportional(0.2770651827397046);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.01903417824392974));
                c.brake.set(Controller.proportionalFeedforward(0.016179051507340277));

                c.headingFeedback.set(Controller.proportional(4.05609069197251));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05258583561110165, 0.008958983023915956));

                c.linearBrakeCoefficients.set(Matrix.diag(0.0595903003451622, 0.11913937165326437));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0020775709895768024, 8.395914201264272E-4));

                c.maxAchievableForwardVelocity.set(53.55206564918301);
                c.maxAchievableStrafeVelocity.set(53.433604082520425);
                c.naturalForwardDeceleration.set(61.71974793901983);
                c.naturalStrafeDeceleration.set(61.90550004000426);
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
