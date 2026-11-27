package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;

/**
 * Stays put. Waits until the Limelight sees the goal tag, then shoots the preload:
 * shooter on -> (at speed) -> short gap -> indexer on -> short gap -> intake on -> run FEED_S -> all off.
 */
@Autonomous(name = "Preload Shot", group = "Match")
public class PreloadShot extends LinearOpMode {

    // ---- Timing ----
    private static final double TAG_TIMEOUT_S = 10.0;    // no tag after this long -> shoot anyway
    private static final double SPIN_UP_MAX_S = 3.0;     // move on even if the shooter isn't quite at speed
    private static final double GAP_SHOOTER_TO_INDEXER_S = 0.3;
    private static final double GAP_INDEXER_TO_INTAKE_S = 0.3;
    private static final double FEED_S = 5.0;            // all three run together this long

    // ---- Shooter values: start from RobotConfig's POLLEN far-spot values. Changeable in the INIT menu. ----
    private static double autoRpm = RobotConfig.POLLEN_SPOT_RPMS[2];
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();
    static {                                             // POLLEN values from RobotConfig
        gains.kP = RobotConfig.POLLEN_SHOOTER_KP;
        gains.kI = RobotConfig.POLLEN_SHOOTER_KI;
        gains.kD = RobotConfig.POLLEN_SHOOTER_KD;
        gains.kF = RobotConfig.POLLEN_SHOOTER_KF;
    }

    private VisionSubsystem.Alliance alliance = VisionSubsystem.Alliance.RED;
    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private final DriverMenu menu = new DriverMenu();
    private String step = "init";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new ShooterSubsystem(hardwareMap);
        shooter.setGains(gains);
        indexer = new IndexerSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);

        menu.add("Alliance", () -> alliance.name(), this::toggleAlliance, this::toggleAlliance)
            .add("Shooter RPM", () -> String.format("%.0f", autoRpm),
                        () -> autoRpm = Range.clip(autoRpm + 10, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> autoRpm = Range.clip(autoRpm - 10, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("Indexer speed", () -> String.format("%.0f%%", indexerPercent),
                        () -> indexerPercent = Range.clip(indexerPercent + 5, 0, 100),
                        () -> indexerPercent = Range.clip(indexerPercent - 5, 0, 100));
        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            menu.show(telemetry);
            telemetry.addLine();
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.update();
        }
        if (isStopRequested()) return;
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());

        // ---- 1. Wait for the Limelight to see the tag ----
        step = "waiting for tag";
        runUntil(vision::hasTarget, TAG_TIMEOUT_S);
        if (!vision.hasTarget()) step = "no tag after " + TAG_TIMEOUT_S + " s, shooting anyway";

        // ---- 2. Shooter on, wait until at speed ----
        step = "shooter spinning up";
        shooter.setTargetRpm(autoRpm);
        shooter.spinUp();
        runUntil(shooter::atSpeed, SPIN_UP_MAX_S);
        runFor(GAP_SHOOTER_TO_INDEXER_S);

        // ---- 3. Indexer on ----
        step = "indexer on";
        indexer.feed();
        runFor(GAP_INDEXER_TO_INTAKE_S);

        // ---- 4. Intake on, all three run ----
        step = "shooting (shooter + indexer + intake)";
        intake.in();
        runFor(FEED_S);

        intake.stop();
        indexer.stop();
        shooter.stop();
        step = "done";
        while (opModeIsActive()) updateAll();
    }

    private void toggleAlliance() {
        alliance = alliance == VisionSubsystem.Alliance.RED
                ? VisionSubsystem.Alliance.BLUE : VisionSubsystem.Alliance.RED;
    }

    private void runFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        runUntil(() -> timer.seconds() >= seconds, Double.MAX_VALUE);
    }

    private void runUntil(BooleanSupplier done, double timeoutS) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !done.getAsBoolean() && timer.seconds() < timeoutS) {
            updateAll();
        }
    }

    private void updateAll() {
        menu.update(gamepad1);
        shooter.setTargetRpm(autoRpm);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        if (indexer.isFeeding()) indexer.feed(); // re-apply the speed while feeding
        vision.update();
        shooter.update();

        telemetry.addData("Step", step);
        telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
        telemetry.addData("Shooter", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }
}
