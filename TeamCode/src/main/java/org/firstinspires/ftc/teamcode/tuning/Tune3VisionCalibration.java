package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@TeleOp(name = "Tune 3: Vision Calibration", group = "Tuning")
public class Tune3VisionCalibration extends OpMode {
    private VisionSubsystem vision;
    private double knownDistanceIn = 48;

    @Override
    public void init() {
        vision = new VisionSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.x) vision.setAlliance(VisionSubsystem.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(VisionSubsystem.Alliance.RED);
        if (gamepad1.dpadUpWasPressed()) knownDistanceIn += 1;
        if (gamepad1.dpadDownWasPressed()) knownDistanceIn -= 1;
        if (gamepad1.dpadRightWasPressed()) knownDistanceIn += 12;
        if (gamepad1.dpadLeftWasPressed()) knownDistanceIn -= 12;
        if (gamepad1.yWasPressed()) RobotConfig.VISION_USE_ROLL_CHECK = !RobotConfig.VISION_USE_ROLL_CHECK;

        vision.update();

        if (gamepad1.aWasPressed() && vision.hasTarget()) {
            RobotConfig.CAMERA_PITCH_DEG = vision.pitchForKnownDistance(knownDistanceIn);
        }

        telemetry.addData("Alliance", "%s  (X blue, B red)", vision.getAlliance());
        telemetry.addData("Roll check", "%s  (Y toggles)", RobotConfig.VISION_USE_ROLL_CHECK ? "ON" : "off");
        telemetry.addLine();
        if (vision.hasTarget()) {
            telemetry.addData("Picked CELL", "%s, %d tags", vision.cellName(), vision.getTagCount());
            telemetry.addData("tx / ty (deg)", "%.2f / %.2f", vision.getTxDeg(), vision.getTyDeg());
            telemetry.addData("Distance now (in)", "%.1f", vision.getDistanceIn());
            telemetry.addLine();
            telemetry.addData("Known distance (in)", "%.0f", knownDistanceIn);
            telemetry.addData("Pitch that matches it", "%.2f deg  (A = use)", vision.pitchForKnownDistance(knownDistanceIn));
        } else {
            telemetry.addLine("No alliance tags seen. Check the pipeline is AprilTag 36h11.");
        }
        telemetry.addLine();
        telemetry.addData("CAMERA_PITCH_DEG", "%.2f", RobotConfig.CAMERA_PITCH_DEG);
        telemetry.addData("CAMERA_HEIGHT_IN / TAG_HEIGHT_IN", "%.1f / %.1f",
                RobotConfig.CAMERA_HEIGHT_IN, RobotConfig.TAG_HEIGHT_IN);
        telemetry.addLine();
        telemetry.addLine("Every alliance tag seen:");
        telemetry.addLine(vision.getDebug());
        telemetry.update();
    }
}
