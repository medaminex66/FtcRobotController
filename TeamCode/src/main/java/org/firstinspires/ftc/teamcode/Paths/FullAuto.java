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
import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;

public abstract class FullAuto extends LinearOpMode {

    private static final double SPIN_UP_MAX_S = 3.0;
    private static final double FEED_S = 5.0;

    private static final int SWEEPS = 3;
    private static final double HEADING = 90;
    private static final double START_X = 56, START_Y = 8;
    private static final double WALL_GAP = 9.0;
    private static final double NEAR_X = 24;
    private static final double CORNER_X = WALL_GAP - 6;
    private static final double LEG_TIMEOUT_S = 3.0;

    private static final double STALL_WINDOW_S = 0.2;
    private static final double STALL_MIN_IN = 0.4;
    private static final double STALL_GRACE_S = 0.4;
    private int wallHits = 0;

    private static final int ALIGN_TRIES = 3;
    private static final double ALIGN_TOL_DEG = RobotConfig.AIM_TOLERANCE_DEG;
    private static final double ALIGN_TURN_TIMEOUT_S = 1.0;
    private static final double TAG_WAIT_S = 0.5;
    private static final double SETTLE_S = 0.15;

    private static final double PARK_X = WALL_GAP;
    private static final double PARK_Y = 102.3;
    private static final double PARK_CTRL_X = 14.5;
    private static final double PARK_CTRL_Y = 50.5;
    private static final double PARK_TIMEOUT_S = 5.0;

    private static double autoRpm = RobotConfig.POLLEN_AUTO_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();

    private static final double RPM_STEP = 10;
    private static final double KP_STEP = 0.0005;
    private static final double KI_STEP = 0.0001;
    private static final double KD_STEP = 0.0001;
    private static final double KF_STEP = 0.02;

    private final VisionSubsystem.Alliance alliance;

    protected FullAuto(VisionSubsystem.Alliance alliance) {
        this.alliance = alliance;
    }

    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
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
        targeting = new TargetingSubsystem(vision);
        follower = Constants.create(hardwareMap);

        menu.add("Shooter RPM", () -> String.format("%.0f", autoRpm),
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
            telemetry.addData("Alliance", alliance + " tag (paths are always the BLUE ones)");
            telemetry.addData("Place robot at", "x %.0f  y %.0f  facing %.0f°  (both alliances)",
                    144 - START_X, 144 - START_Y, HEADING + 180);
            telemetry.addData("Piece", "POLLEN");
            telemetry.addLine("Auto-only values: TeleOp keeps its own.");
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.update();
        }
        if (isStopRequested()) return;
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        follower.setPose(pose(START_X, START_Y));

        shoot("1st");

        Pose start = pose(START_X, START_Y);
        Pose near = pose(NEAR_X, WALL_GAP);
        Pose corner = pose(CORNER_X, WALL_GAP);
        intake.in();
        step = "to the side";
        drive(near);
        for (int i = 1; i <= SWEEPS && opModeIsActive(); i++) {
            step = "sweep " + i + "/" + SWEEPS + " -> corner";
            drive(corner);
            step = "sweep " + i + "/" + SWEEPS + " -> back";
            drive(near);
        }
        intake.stop();

        shooter.setTargetRpm(autoRpm);
        shooter.spinUp();
        step = "back to the start spot";
        drive(start);
        alignToTag();
        shoot("2nd");

        step = "parking";
        Pose here = follower.pose();
        Pose park = pose(PARK_X, PARK_Y);
        runPath(Paths.curve(here, pose(PARK_CTRL_X, PARK_CTRL_Y), park).linear(here, park), PARK_TIMEOUT_S);

        step = "done";
        while (opModeIsActive()) updateAll();
    }

    private void alignToTag() {
        for (int i = 1; i <= ALIGN_TRIES && opModeIsActive(); i++) {
            step = "aligning " + i + "/" + ALIGN_TRIES + ": looking for tag";
            runFor(SETTLE_S);
            runUntil(targeting::hasTarget, TAG_WAIT_S);
            if (!targeting.hasTarget()) {
                step = "aligning: no tag, shooting from here";
                break;
            }
            double errDeg = targeting.getAimErrorDeg();
            if (Math.abs(errDeg) < ALIGN_TOL_DEG) break;

            Pose p = follower.pose();
            double targetRad = p.heading() - Math.toRadians(errDeg);
            step = String.format("aligning %d/%d: turning %.1f°", i, ALIGN_TRIES, -errDeg);
            follower.hold(new Pose(p.x(), p.y(), targetRad));
            runUntil(() -> Math.abs(headingErrorDeg(targetRad)) < ALIGN_TOL_DEG, ALIGN_TURN_TIMEOUT_S);
        }
        follower.stop();
        runFor(SETTLE_S);
    }

    private double headingErrorDeg(double targetRad) {
        double e = targetRad - follower.pose().heading();
        return Math.toDegrees(Math.atan2(Math.sin(e), Math.cos(e)));
    }

    private void shoot(String which) {
        step = which + " shot: spinning up";
        shooter.setTargetRpm(autoRpm);
        shooter.spinUp();
        runUntil(shooter::atSpeed, SPIN_UP_MAX_S);

        step = which + " shot: shooting (shooter + indexer + intake)";
        indexer.feed();
        intake.in();
        runFor(FEED_S);

        indexer.stop();
        intake.stop();
        shooter.stop();
    }

    private double pollenRpm() {
        return DistanceRpm.rpmOr(targeting, RobotConfig.POLLEN_AUTO_RPM, true);
    }

    private Pose pose(double x, double y) {
        return poseFactory.of(144 - x, 144 - y, HEADING + 180);
    }

    private void drive(Pose to) {
        Pose from = follower.pose();
        runPath(Paths.line(from, to).linear(from, to), LEG_TIMEOUT_S);
    }

    private void runPath(Path path, double timeoutS) {
        follower.follow(path);
        ElapsedTime legTimer = new ElapsedTime();
        ElapsedTime windowTimer = new ElapsedTime();
        Pose[] last = { follower.pose() };
        boolean[] hitWall = { false };
        runUntil(() -> {
            if (!follower.following()) return true;
            if (windowTimer.seconds() < STALL_WINDOW_S) return false;
            Pose p = follower.pose();
            double moved = Math.hypot(p.x() - last[0].x(), p.y() - last[0].y());
            last[0] = p;
            windowTimer.reset();
            if (legTimer.seconds() > STALL_GRACE_S && moved < STALL_MIN_IN) hitWall[0] = true;
            return hitWall[0];
        }, timeoutS);
        if (hitWall[0]) {
            follower.stop();
            wallHits++;
        }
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
        targeting.update();
        shooter.update();
        follower.update();

        telemetry.addData("Step", step);
        telemetry.addData("Shooter (POLLEN)", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        Pose p = follower.pose();
        telemetry.addData("Wall hits", wallHits);
        telemetry.addData("Tag", targeting.hasTarget()
                ? String.format("%.1f° off", targeting.getAimErrorDeg()) : "none");
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }
}
