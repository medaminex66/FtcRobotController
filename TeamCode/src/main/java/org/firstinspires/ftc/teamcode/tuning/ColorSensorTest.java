package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.teamcode.subsystems.IndexerColorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerColorSubsystem.Seen;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp(name = "Color Sensor Test (indexer)", group = "Tuning")
public class ColorSensorTest extends LinearOpMode {

    @Override
    public void runOpMode() {
        IndexerColorSubsystem main = new IndexerColorSubsystem(hardwareMap);
        IndexerColorSubsystem up = IndexerColorSubsystem.tryCreate(hardwareMap, RobotConfig.UP_COLOR);
        IndexerColorSubsystem color = main;
        int redCount = 0, blueCount = 0;

        telemetry.addLine("Color sensor ready. Press start, then hold a piece in front of it.");
        telemetry.addData("Sensors", "%s, %s", RobotConfig.INDEXER_COLOR,
                up == null ? RobotConfig.UP_COLOR + " NOT IN CONFIG" : RobotConfig.UP_COLOR);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            if (gamepad1.crossWasPressed() && up != null) {
                color = color == main ? up : main;
                redCount = 0;
                blueCount = 0;
            }
            if (gamepad1.dpadRightWasPressed()) IndexerColorSubsystem.PRESENT_CM += 0.5;
            if (gamepad1.dpadLeftWasPressed())
                IndexerColorSubsystem.PRESENT_CM = Math.max(0.5, IndexerColorSubsystem.PRESENT_CM - 0.5);
            if (gamepad1.circleWasPressed()) IndexerColorSubsystem.USE_DISTANCE = !IndexerColorSubsystem.USE_DISTANCE;
            if (gamepad1.dpadUpWasPressed()) color.setGain(color.getGain() + 1);
            if (gamepad1.dpadDownWasPressed()) color.setGain(color.getGain() - 1);

            color.update();
            if (color.consumeNewPiece()) {
                if (color.getSeen() == Seen.RED) { gamepad1.rumble(400); redCount++; }
                if (color.getSeen() == Seen.BLUE) { gamepad1.rumbleBlips(2); blueCount++; }
            }

            Seen seen = color.getSeen();
            NormalizedRGBA c = color.getRgba();
            telemetry.addData("Showing (CROSS switches)", color.getName());
            telemetry.addData("SEES", seen == Seen.RED ? ">>> RED <<<"
                    : seen == Seen.BLUE ? ">>> BLUE <<<" : "nothing");
            telemetry.addData("Hue / Sat / Val", "%.0f° / %.2f / %.3f",
                    color.getHue(), color.getSaturation(), color.getValue());
            telemetry.addData("RGB", "%.3f  %.3f  %.3f", c.red, c.green, c.blue);
            double cm = color.getDistanceCm();
            if (!Double.isNaN(cm)) telemetry.addData("Distance", "%.1f cm   %s", cm,
                    color.isPresent() ? "PIECE THERE" : "empty");
            else telemetry.addLine("Distance: this sensor can't measure it (color only)");
            telemetry.addData("Distance trigger (CIRCLE, D-pad L/R)", "%s  piece if <= %.1f cm",
                    IndexerColorSubsystem.USE_DISTANCE ? "ON" : "OFF", IndexerColorSubsystem.PRESENT_CM);
            telemetry.addData("Gain (D-pad up/down)", "%.0f", color.getGain());
            telemetry.addData("Seen so far", "RED %d   BLUE %d", redCount, blueCount);
            telemetry.addLine();
            telemetry.addLine(String.format("RED = hue >= %.0f or <= %.0f, BLUE = hue %.0f-%.0f, sat >= %.2f",
                    IndexerColorSubsystem.RED_HUE_LOW, IndexerColorSubsystem.RED_HUE_HIGH,
                    IndexerColorSubsystem.BLUE_HUE_LOW, IndexerColorSubsystem.BLUE_HUE_HIGH,
                    IndexerColorSubsystem.MIN_SATURATION));
            telemetry.update();
        }
    }
}
