package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Servo Test", group = "Tuning")
public class TwoServoTest extends LinearOpMode {
    private static final String SERVO_NAME = "servo1";
    private static final double STEP = 0.05;

    private double forthPos = 0.8;
    private double backPos = 0.2;

    @Override
    public void runOpMode() {
        Servo servo = hardwareMap.get(Servo.class, SERVO_NAME);
        boolean reversed = false;
        boolean forth = false;

        telemetry.addLine("Press start. Servo doesn't move until you press CROSS or CIRCLE.");
        telemetry.addData("Name", SERVO_NAME);
        telemetry.update();
        waitForStart();

        boolean moved = false;
        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed())    { forth = true;  moved = true; }
            if (gamepad1.circleWasPressed())   { forth = false; moved = true; }
            if (gamepad1.triangleWasPressed()) reversed = !reversed;
            if (gamepad1.dpadUpWasPressed())    forthPos = Range.clip(forthPos + STEP, 0, 1);
            if (gamepad1.dpadDownWasPressed())  forthPos = Range.clip(forthPos - STEP, 0, 1);
            if (gamepad1.dpadRightWasPressed()) backPos = Range.clip(backPos + STEP, 0, 1);
            if (gamepad1.dpadLeftWasPressed())  backPos = Range.clip(backPos - STEP, 0, 1);

            servo.setDirection(reversed ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
            double target = forth ? forthPos : backPos;
            if (moved) servo.setPosition(target);

            telemetry.addData("Going", moved ? (forth ? "FORTH" : "BACK") : "not moved yet");
            telemetry.addData("Target", "%.2f", target);
            telemetry.addData("FORTH pos (D-pad up/down)", "%.2f", forthPos);
            telemetry.addData("BACK pos (D-pad left/right)", "%.2f", backPos);
            telemetry.addData("Reversed (TRIANGLE)", reversed ? "yes" : "no");
            telemetry.addLine();
            telemetry.addLine("CROSS = forth   CIRCLE = back");
            telemetry.update();
        }
    }
}
