package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
@TeleOp
public class toptest extends OpMode {
    private static final double TRIGGER_THRESHOLD = 0.1;

    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        indexer = new IndexerSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) shooter.adjustRpm(RobotConfig.SHOOTER_RPM_STEP);
        if (gamepad1.dpadDownWasPressed()) shooter.adjustRpm(-RobotConfig.SHOOTER_RPM_STEP);

        if (gamepad1.left_bumper) {
            indexer.feed();
        }
        if (gamepad1.b) {
            indexer.negfeed();
        }

        if (gamepad1.right_bumper) {
            shooter.spinUp();
            if (shooter.atSpeed()) {
                indexer.feed();
            } else {
                indexer.stop();
            }
        } else {
            shooter.stop();
            indexer.stop();
        }

        shooter.update();

        telemetry.addData("Target RPM", "%.0f", shooter.getTargetRpm());
        telemetry.addData("Left RPM", "%.0f", shooter.getLeftRpm());
        telemetry.addData("Right RPM", "%.0f", shooter.getRightRpm());
        telemetry.addData("At speed", shooter.atSpeed() ? "YES" : "no");
        telemetry.addData("Indexer", indexer.isFeeding() ? "FEEDING" : "stopped");
        telemetry.update();
    }

    @Override
    public void stop() {
        indexer.stop();
        shooter.stop();
    }
}
