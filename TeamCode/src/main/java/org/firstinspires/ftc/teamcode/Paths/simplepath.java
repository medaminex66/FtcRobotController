package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;


@Autonomous
public class simplepath extends LinearOpMode {

    private static final double SPIN_UP_MAX_S = 3.0;     // start feeding after this even if not at speed
    private static final double FEED_S = 5.0;            // shooter + indexer + intake run time
    private static final int POLLEN_SPOT = 2;            // fallback RPM: POLLEN far spot (no POLLEN map yet)

    // ---- AUTO-ONLY shooter settings (changed in the INIT menu, never touch TeleOp) ----
    // static = the menu values are kept between auto runs until the robot app restarts.
    // These are the starting values after a restart; put good ones here once you find them.
    private static double autoRpm = 2580;
    private static double indexerPercent = 70;           // corkscrew speed
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();

    private static final double RPM_STEP = 10;
    private static final double KP_STEP = 0.0005;
    private static final double KI_STEP = 0.0001;
    private static final double KD_STEP = 0.0001;
    private static final double KF_STEP = 0.02;

    private VisionSubsystem.Alliance alliance = VisionSubsystem.Alliance.RED;

    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final DriverMenu menu = new DriverMenu();

    private String step = "init";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        shooter = new ShooterSubsystem(hardwareMap);
        shooter.setGains(gains); // auto's own PIDF, not RobotConfig's
        indexer = new IndexerSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        // Camera is only used for the distance -> RPM map (once POLLEN has one).
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);

        menu.add("Alliance", () -> alliance.name(), this::toggleAlliance, this::toggleAlliance)
            .add("Shooter RPM", () -> String.format("%.0f", autoRpm),
                        () -> autoRpm = Range.clip(autoRpm + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> autoRpm = Range.clip(autoRpm - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("P", () -> String.format("%.4f", gains.kP),
                        () -> gains.kP += KP_STEP, () -> gains.kP = Math.max(0, gains.kP - KP_STEP))
            .add("I", () -> String.format("%.4f", gains.kI),
                        () -> gains.kI += KI_STEP, () -> gains.kI = Math.max(0, gains.kI - KI_STEP))
            .add("D", () -> String.format("%.4f", gains.kD),
                        () -> gains.kD += KD_STEP, () -> gains.kD = Math.max(0, gains.kD - KD_STEP))
            .add("F (x tuned kV)", () -> String.format("%.2f", gains.kF),
                        () -> gains.kF += KF_STEP, () -> gains.kF = Math.max(0, gains.kF - KF_STEP))
            .add("Indexer speed", () -> String.format("%.0f%%", indexerPercent),
                        () -> indexerPercent = Range.clip(indexerPercent + 5, 0, 100),
                        () -> indexerPercent = Range.clip(indexerPercent - 5, 0, 100));
        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            menu.show(telemetry);
            telemetry.addLine();
            telemetry.addData("Piece", "POLLEN");
            telemetry.addLine("Auto-only values: TeleOp keeps its own.");
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.update();
        }
        if (isStopRequested()) return;
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());

        // ---- 1. Spin up ----
        step = "spinning up";
        shooter.setTargetRpm(autoRpm);
        shooter.spinUp();
        runUntil(shooter::atSpeed, SPIN_UP_MAX_S);

        // ---- 2. Shoot POLLEN: shooter + indexer + intake for FEED_S ----
        step = "shooting (shooter + indexer + intake)";
        indexer.feed();
        intake.in();
        runFor(FEED_S);

        indexer.stop();
        intake.stop();
        shooter.stop();

        step = "done";
        while (opModeIsActive()) updateAll();
    }

    /** POLLEN RPM from the Limelight distance map, or the POLLEN far-spot RPM if there's no map / no tag. */
    private double pollenRpm() {
        return DistanceRpm.rpmOr(targeting, RobotConfig.POLLEN_SPOT_RPMS[POLLEN_SPOT], true);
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
        // The menu still works while it runs, so you can watch a change take effect.
        menu.update(gamepad1);
        shooter.setTargetRpm(autoRpm);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        if (indexer.isFeeding()) indexer.feed(); // re-apply the speed while feeding
        vision.update();
        targeting.update();
        shooter.update();

        telemetry.addData("Step", step);
        telemetry.addData("Shooter (POLLEN)", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }
}
