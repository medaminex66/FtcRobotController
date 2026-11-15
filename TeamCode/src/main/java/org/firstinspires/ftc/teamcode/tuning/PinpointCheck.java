package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp(name = "Pinpoint Check", group = "Tuning")
public class PinpointCheck extends OpMode {
    private GoBildaPinpointDriver pinpoint;
    private double yawScalar = 1.0;

    @Override
    public void init() {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) {
            yawScalar = -1.0;
            pinpoint.setYawScalar(yawScalar);
        }
        if (gamepad1.bWasPressed()) {
            yawScalar = 1.0;
            pinpoint.setYawScalar(yawScalar);
        }
        if (gamepad1.xWasPressed()) pinpoint.resetPosAndIMU();

        pinpoint.update();
        telemetry.addData("Status", "%s   (must be READY)", pinpoint.getDeviceStatus());
        telemetry.addData("RAW heading (deg)", "%.1f   turn LEFT = must go UP", pinpoint.getHeading(AngleUnit.DEGREES));
        telemetry.addData("RAW X / Y (in)", "%.1f / %.1f", pinpoint.getPosX(DistanceUnit.INCH), pinpoint.getPosY(DistanceUnit.INCH));
        telemetry.addData("Encoder X / Y (ticks)", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
        telemetry.addData("Yaw scalar sent", "%.0f   (A = try -1, B = back to 1)", yawScalar);
        telemetry.addData("Yaw scalar on device", "%.3f", pinpoint.getYawScalar());
        telemetry.addLine("X = reset to 0 (keep the robot still)");
        telemetry.update();
    }
}
