package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp(name = "Ramp Test", group = "Tuning")
public class RampTest extends LinearOpMode {

    private static final double SWEEP_PER_S = 0.05;

    @Override
    public void runOpMode() {
        RampSubsystem ramp = new RampSubsystem(hardwareMap);
        double downPos = ramp.getDownPos();
        double upPos = ramp.getUpPos();
        double pos = downPos;
        boolean atUp = false;
        boolean sweeping = false;
        double sweepTarget = upPos;
        String saved = "";

        telemetry.addData("Servo", ramp.isConnected() ? "\"" + RobotConfig.RAMP + "\" found"
                : "NOT FOUND - add a Servo named \"" + RobotConfig.RAMP + "\" to the robot config");
        telemetry.addData("Loaded", ramp.spotsSource());
        telemetry.addLine("Press START. The servo goes to the saved DOWN spot.");
        telemetry.update();
        waitForStart();
        ramp.setPosition(pos);
        ElapsedTime loop = new ElapsedTime();

        while (opModeIsActive()) {
            double dt = loop.seconds();
            loop.reset();
            double step = gamepad1.left_bumper || gamepad1.right_bumper ? 0.05 : 0.01;
            if (gamepad1.dpadUpWasPressed())   { pos = Range.clip(pos + step, 0, 1); sweeping = false; }
            if (gamepad1.dpadDownWasPressed()) { pos = Range.clip(pos - step, 0, 1); sweeping = false; }
            if (gamepad1.crossWasPressed()) {
                downPos = pos;
                RampSubsystem.saveSpots(downPos, upPos);
                saved = String.format("DOWN %.2f saved to the Control Hub", downPos);
            }
            if (gamepad1.triangleWasPressed()) {
                upPos = pos;
                RampSubsystem.saveSpots(downPos, upPos);
                saved = String.format("UP %.2f saved to the Control Hub", upPos);
            }
            if (gamepad1.circleWasPressed()) {
                atUp = !atUp;
                pos = atUp ? upPos : downPos;
                sweeping = false;
            }
            if (gamepad1.squareWasPressed()) {
                sweepTarget = Math.abs(pos - upPos) >= Math.abs(pos - downPos) ? upPos : downPos;
                sweeping = true;
            }
            if (gamepad1.optionsWasPressed()) {
                RampSubsystem.clearSaved();
                downPos = RobotConfig.RAMP_DOWN_POS;
                upPos = RobotConfig.RAMP_UP_POS;
                saved = "saved spots forgotten: back to RobotConfig";
            }
            if (sweeping) {
                double move = SWEEP_PER_S * dt;
                if (Math.abs(sweepTarget - pos) <= move) {
                    pos = sweepTarget;
                    sweeping = false;
                } else {
                    pos += Math.signum(sweepTarget - pos) * move;
                }
            }
            ramp.setPosition(pos);

            telemetry.addData("Position now", "%.3f%s", pos, sweeping ? "   (sweeping...)" : "");
            telemetry.addData("DOWN (CROSS saves)", "%.2f", downPos);
            telemetry.addData("UP (TRIANGLE saves)", "%.2f", upPos);
            if (!saved.isEmpty()) telemetry.addData("Saved", saved);
            telemetry.addLine();
            telemetry.addLine("D-pad up/down = move (hold a bumper for big steps)");
            telemetry.addLine("CIRCLE = jump UP/DOWN   SQUARE = slow sweep (watch for a dip)");
            telemetry.addLine("OPTIONS = forget saved spots");
            telemetry.update();
        }
    }
}
