package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.RevServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp(name = "REV Servo Test", group = "Tuning")
public class RevServoTest extends LinearOpMode {

    private static String spot(double position) {
        return String.format("%.3f  (%.0f deg)", position, position * RobotConfig.REV_SERVO_RANGE_DEG);
    }

    @Override
    public void runOpMode() {
        RevServoSubsystem servo = new RevServoSubsystem(hardwareMap);
        double pos1 = servo.getPos1();
        double pos2 = servo.getPos2();
        double pos = pos1;
        boolean atSpot2 = false;
        String use1 = RobotConfig.REV_SERVO_OPEN_IS_SPOT_2 ? "CLOSED" : "OPEN";
        String use2 = RobotConfig.REV_SERVO_OPEN_IS_SPOT_2 ? "OPEN" : "CLOSED";
        String saved = "";

        telemetry.addData("Servo", servo.isConnected() ? "\"" + RobotConfig.REV_SERVO + "\" found"
                : "NOT FOUND - add a Servo named \"" + RobotConfig.REV_SERVO + "\" to the robot config");
        telemetry.addData("Loaded", servo.spotsSource());
        telemetry.addLine("Press START. The servo goes to the saved SPOT 1.");
        telemetry.update();
        waitForStart();
        servo.setPosition(pos);

        while (opModeIsActive()) {
            double step = gamepad1.left_bumper || gamepad1.right_bumper ? 0.05 : 0.01;
            if (gamepad1.dpadUpWasPressed())   pos = Range.clip(pos + step, 0, 1);
            if (gamepad1.dpadDownWasPressed()) pos = Range.clip(pos - step, 0, 1);
            double degree = 1 / RobotConfig.REV_SERVO_RANGE_DEG;
            if (gamepad1.dpadRightWasPressed()) pos = Range.clip(pos + degree, 0, 1);
            if (gamepad1.dpadLeftWasPressed())  pos = Range.clip(pos - degree, 0, 1);
            if (gamepad1.crossWasPressed()) {
                pos1 = pos;
                servo.saveSpots(pos1, pos2);
                saved = "SPOT 1 " + spot(pos1) + " saved to the Control Hub";
            }
            if (gamepad1.triangleWasPressed()) {
                pos2 = pos;
                servo.saveSpots(pos1, pos2);
                saved = "SPOT 2 " + spot(pos2) + " saved to the Control Hub";
            }
            if (gamepad1.circleWasPressed()) {
                atSpot2 = !atSpot2;
                pos = atSpot2 ? pos2 : pos1;
            }
            if (gamepad1.optionsWasPressed()) {
                servo.clearSaved();
                pos1 = RobotConfig.REV_SERVO_POS_1;
                pos2 = RobotConfig.REV_SERVO_POS_2;
                saved = "saved spots forgotten: back to RobotConfig";
            }
            servo.setPosition(pos);

            telemetry.addData("Position now", spot(pos));
            telemetry.addData("SPOT 1 = " + use1 + " (CROSS saves)", spot(pos1));
            telemetry.addData("SPOT 2 = " + use2 + " (TRIANGLE saves)", spot(pos2));
            if (!saved.isEmpty()) telemetry.addData("Saved", saved);
            telemetry.addLine();
            telemetry.addLine("D-pad left/right = 1 degree at a time");
            telemetry.addLine("D-pad up/down = move (hold a bumper for big steps)");
            telemetry.addLine("CIRCLE = jump between the spots   OPTIONS = forget saved spots");
            telemetry.update();
        }
    }
}
