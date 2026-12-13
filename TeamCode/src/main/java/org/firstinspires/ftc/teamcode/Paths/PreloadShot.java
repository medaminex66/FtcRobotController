package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;

@Autonomous(name = "Preload Shot + Park", group = "Match")
public class PreloadShot extends LinearOpMode {
    private static final double TAG_TIMEOUT_S = 10.0;
    private static final double SPIN_UP_MAX_S = 3.0;
    private static final double GAP_SHOOTER_TO_INDEXER_S = 0.3;
    private static final double GAP_INDEXER_TO_INTAKE_S = 0.3;
    private static final double FEED_S = 5.0;

    private static final double START_X = 59.6, START_Y = 133.2, START_H = 270;
    private static final double PARK_CTRL_X = 53.4, PARK_CTRL_Y = 104;
    private static final double PARK_X = 9, PARK_Y = 111, PARK_H = 180;
    private static final double PARK_TIMEOUT_S = 5.0;
    private static final double STALL_WINDOW_S = 0.2;
    private static final double STALL_MIN_IN = 0.4;
    private static final double STALL_GRACE_S = 0.4;

    private static double autoRpm = RobotConfig.POLLEN_AUTO_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();

    private VisionSubsystem.Alliance alliance = VisionSubsystem.Alliance.RED;
    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final DriverMenu menu = new DriverMenu();
    private String step = "init";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new ShooterSubsystem(hardwareMap);
        ShooterTune.load(ShooterTune.Piece.POLLEN).copyInto(gains);
        shooter.setGains(gains);
        indexer = new IndexerSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        follower = Constants.create(hardwareMap);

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
            telemetry.addData("Place robot at", "x %.1f  y %.1f  facing %.0f°", START_X, START_Y, START_H);
            telemetry.update();
        }
        if (isStopRequested()) return;
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        follower.setPose(pose(START_X, START_Y, START_H));

        step = "waiting for tag";
        runUntil(vision::hasTarget, TAG_TIMEOUT_S);
        if (!vision.hasTarget()) step = "no tag after " + TAG_TIMEOUT_S + " s, shooting anyway";

        step = "shooter spinning up";
        shooter.setTargetRpm(autoRpm);
        shooter.spinUp();
        runUntil(shooter::atSpeed, SPIN_UP_MAX_S);
        runFor(GAP_SHOOTER_TO_INDEXER_S);

        step = "indexer on";
        indexer.feed();
        runFor(GAP_INDEXER_TO_INTAKE_S);

        step = "shooting (shooter + indexer + intake)";
        intake.in();
        runFor(FEED_S);

        intake.stop();
        indexer.stop();
        shooter.stop();

        step = "parking";
        Pose here = follower.pose();
        double turn = Math.toRadians(PARK_H) - here.heading();
        turn = Math.atan2(Math.sin(turn), Math.cos(turn));
        Pose park = new Pose(PARK_X, PARK_Y, here.heading() + turn);
        String how = runPath(Paths.curve(here, pose(PARK_CTRL_X, PARK_CTRL_Y, PARK_H), park).linear(here, park), PARK_TIMEOUT_S);

        step = "done (park: " + how + ")";
        while (opModeIsActive()) updateAll();
    }

    private Pose pose(double x, double y, double headingDeg) {
        return poseFactory.of(x, y, headingDeg);
    }

    private String runPath(Path path, double timeoutS) {
        follower.follow(path);
        ElapsedTime legTimer = new ElapsedTime();
        ElapsedTime windowTimer = new ElapsedTime();
        Pose[] last = { follower.pose() };
        boolean[] hitWall = { false };
        runUntil(() -> {
            if (!follower.following()) return true;
            if (windowTimer.seconds() < STALL_WINDOW_S) return false;
            Pose p = follower.pose();
            double dh = Math.atan2(Math.sin(p.heading() - last[0].heading()), Math.cos(p.heading() - last[0].heading()));
            double moved = Math.hypot(p.x() - last[0].x(), p.y() - last[0].y()) + 8 * Math.abs(dh);
            last[0] = p;
            windowTimer.reset();
            if (legTimer.seconds() > STALL_GRACE_S && moved < STALL_MIN_IN) hitWall[0] = true;
            return hitWall[0];
        }, timeoutS);
        if (hitWall[0]) {
            follower.stop();
            return "stopped, odometry stopped moving (wall?)";
        }
        if (follower.following()) return "gave up after " + timeoutS + " s";
        return "arrived";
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
        if (indexer.isFeeding()) indexer.feed();
        vision.update();
        shooter.update();
        follower.update();

        telemetry.addData("Step", step);
        telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
        telemetry.addData("Shooter", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        Pose p = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }
}
