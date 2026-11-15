package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp(name = "Indexer Speed Test", group = "Tuning")
public class IndexerSpeedTest extends OpMode {
    private IndexerSubsystem indexer;
    private final ElapsedTime fullTimer = new ElapsedTime();
    private boolean wasFull = false;
    private double measuredMaxTps = 0;
    private double lowestTps = 0, highestTps = 0;
    private boolean wasFeeding = false;

    @Override
    public void init() {
        indexer = new IndexerSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) indexer.adjustSpeed(5);
        if (gamepad1.dpadDownWasPressed()) indexer.adjustSpeed(-5);
        if (gamepad1.dpadRightWasPressed()) { RobotConfig.INDEXER_P_SCALE += 0.05; indexer.applyPidf(); }
        if (gamepad1.dpadLeftWasPressed()) { RobotConfig.INDEXER_P_SCALE = Math.max(0, RobotConfig.INDEXER_P_SCALE - 0.05); indexer.applyPidf(); }
        if (gamepad1.yWasPressed()) { lowestTps = 0; highestTps = 0; }

        double speed = Math.abs(indexer.getVelocityTps());

        if (gamepad1.a) {
            if (!wasFull) { fullTimer.reset(); measuredMaxTps = 0; }
            wasFull = true;
            indexer.runRawPower(Math.signum(RobotConfig.INDEX_POWER));
            if (fullTimer.seconds() > 1.0) measuredMaxTps = Math.max(measuredMaxTps, speed);
        } else {
            if (wasFull) { indexer.stop(); indexer.useVelocityMode(); }
            wasFull = false;
            if (gamepad1.right_bumper) {
                indexer.useVelocityMode();
                indexer.feed();
                if (!wasFeeding) { fullTimer.reset(); lowestTps = 0; highestTps = 0; }
                if (fullTimer.seconds() > 0.5) {
                    lowestTps = lowestTps == 0 ? speed : Math.min(lowestTps, speed);
                    highestTps = Math.max(highestTps, speed);
                }
                wasFeeding = true;
            } else {
                indexer.stop();
                wasFeeding = false;
            }
        }

        telemetry.addLine("A (hold, NO balls) = full power, measures top speed");
        telemetry.addLine("RB (hold) = feed with PID, put balls through");
        telemetry.addLine("D-pad U/D = speed %   L/R = P scale   Y = clear");
        telemetry.addLine();
        telemetry.addData("Speed now", "%.0f ticks/s", speed);
        if (gamepad1.a && fullTimer.seconds() > 1.0 && speed < 20) {
            telemetry.addLine("!!! NO ENCODER READING: plug the indexer encoder cable into the same port as the motor");
        }
        telemetry.addData("Measured top speed", "%.0f ticks/s", measuredMaxTps);
        telemetry.addData("Target (RB)", "%.0f ticks/s  (%.0f%% of %.0f%% of max)",
                Math.abs(RobotConfig.INDEX_POWER) * indexer.getSpeedPercent() / 100.0 * RobotConfig.INDEXER_SPEED_FRACTION * RobotConfig.INDEXER_MAX_TPS,
                indexer.getSpeedPercent(), RobotConfig.INDEXER_SPEED_FRACTION * 100);
        telemetry.addData("While feeding: lowest / highest", "%.0f / %.0f ticks/s", lowestTps, highestTps);
        telemetry.addData("P scale", "%.2f", RobotConfig.INDEXER_P_SCALE);
        telemetry.addLine();
        telemetry.addLine("--- COPY INTO RobotConfig.java ---");
        telemetry.addLine(String.format("INDEXER_MAX_TPS = %.0f;", measuredMaxTps > 0 ? measuredMaxTps : RobotConfig.INDEXER_MAX_TPS));
        telemetry.addLine(String.format("INDEXER_P_SCALE = %.2f;", RobotConfig.INDEXER_P_SCALE));
        telemetry.update();
    }

    @Override
    public void stop() {
        indexer.stop();
    }
}
