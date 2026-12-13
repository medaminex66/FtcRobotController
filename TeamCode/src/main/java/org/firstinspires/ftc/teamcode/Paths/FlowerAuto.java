package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;

public abstract class FlowerAuto extends LinearOpMode {
    private static final double WALL_GAP = 9.0;
    private static final double FIELD = 144.0;
    private static final double START_X = 60.7, START_Y = 8;
    private static final double FRONT_X = 22.72;
    private static final double FLOWER_X = WALL_GAP - 3;
    private static double flowerY = 46.4;
    private static final double P4_CTRL_X = 28.98, P4_CTRL_Y = 118.88;
    private static final double SHOOT_X = 66.15, SHOOT_Y = 133.43, SHOOT_H = -94;
    private static final double P5_CTRL_X = 18.07, P5_CTRL_Y = 116.86;
    private static final double P5_END_X = 19.22, P5_END_Y = 41.82;
    private static final double P6_END_X = WALL_GAP, P6_END_Y = 19.9;
    private static final double GARDEN_X = WALL_GAP, GARDEN_Y = WALL_GAP - 3;
    private static final double P8_CTRL_X = 16.12, P8_CTRL_Y = 99.36;
    private static final double SHOOT2_X = 70.87, SHOOT2_Y = FIELD - WALL_GAP, SHOOT2_H = -98;
    private static final double PARK_CTRL_X = 53.4, PARK_CTRL_Y = 104;
    private static final double PARK_X = WALL_GAP, PARK_Y = 111;

    private static final double START_H = 90;
    private static final double INTAKE_H = 90;
    private static final double GARDEN_H = 190;
    private static final double PARK_H = 180;

    private static final double SPIN_UP_MAX_S = 3.0;
    private static final double AFTER_ALIGN_S = 0.3;
    private static final double GAP_SHOOTER_TO_INDEXER_S = 0.3;
    private static final double GAP_INDEXER_TO_INTAKE_S = 0.3;
    private static final double FLOWER_WAIT_S = 1.0;
    private static final double LINE_UP_S = 0.25;
    private static final double GARDEN_WAIT_S = 1.0;
    private static final double LEG_TIMEOUT_S = 3.0;
    private static final double LONG_LEG_TIMEOUT_S = 5.0;
    private static final double PARK_TIMEOUT_S = 5.0;

    private static final double STALL_WINDOW_S = 0.2;
    private static final double STALL_MIN_IN = 0.4;
    private static final double STALL_GRACE_S = 0.4;

    private static final int ALIGN_TRIES = 3;
    private static final double ALIGN_TOL_DEG = RobotConfig.AIM_TOLERANCE_DEG;
    private static final double ALIGN_TURN_TIMEOUT_S = 1.0;
    private static final double TAG_WAIT_S = 0.5;
    private static final double SETTLE_S = 0.15;

    private static double rpm1 = RobotConfig.POLLEN_AUTO_RPM;
    private static double rpm2 = RobotConfig.POLLEN_AUTO_RPM;
    private static double rpm3 = RobotConfig.POLLEN_AUTO_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static double feedS = 3.0;
    private static double parkAtS = 26.0;
    private static double gardenSpeed = 0.5;
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();
    private static final double RPM_STEP = 10;

    private static class ParkNow extends RuntimeException {
        ParkNow() { super(null, null, false, false); }
    }

    private final VisionSubsystem.Alliance alliance;

    protected FlowerAuto(VisionSubsystem.Alliance alliance) {
        this.alliance = alliance;
    }

    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private RampSubsystem ramp;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private Follower follower;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final DriverMenu menu = new DriverMenu();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean parking = false;
    private String step = "init";
    private String lastLeg = "";
    private String guardNote = "";
    private double activeRpm = rpm1;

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
        ramp = new RampSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        follower = Constants.create(hardwareMap);

        menu.add("Flower Y (in)", () -> String.format("%.1f", flowerY),
                        () -> flowerY += 0.5,
                        () -> flowerY -= 0.5)
            .add("RPM 1st shot (start)", () -> String.format("%.0f", rpm1),
                        () -> rpm1 = Range.clip(rpm1 + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> rpm1 = Range.clip(rpm1 - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("RPM 2nd shot (after flower)", () -> String.format("%.0f", rpm2),
                        () -> rpm2 = Range.clip(rpm2 + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> rpm2 = Range.clip(rpm2 - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("RPM 3rd shot (after garden)", () -> String.format("%.0f", rpm3),
                        () -> rpm3 = Range.clip(rpm3 + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> rpm3 = Range.clip(rpm3 - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("Indexer speed", () -> String.format("%.0f%%", indexerPercent),
                        () -> indexerPercent = Range.clip(indexerPercent + 5, 0, 100),
                        () -> indexerPercent = Range.clip(indexerPercent - 5, 0, 100))
            .add("Feed time per shot", () -> String.format("%.1f s", feedS),
                        () -> feedS = Range.clip(feedS + 0.5, 0.5, 6),
                        () -> feedS = Range.clip(feedS - 0.5, 0.5, 6))
            .add("Garden drive speed", () -> String.format("%.0f%%", gardenSpeed * 100),
                        () -> gardenSpeed = Range.clip(gardenSpeed + 0.05, 0.1, 1),
                        () -> gardenSpeed = Range.clip(gardenSpeed - 0.05, 0.1, 1))
            .add("Park at (match clock)", () -> String.format("%.0f s", parkAtS),
                        () -> parkAtS = Range.clip(parkAtS + 1, 10, 30),
                        () -> parkAtS = Range.clip(parkAtS - 1, 10, 30));
        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            menu.show(telemetry);
            telemetry.addLine();
            telemetry.addData("Alliance", alliance + " tag (path is the same for both)");
            telemetry.addData("Place robot at", "x %.1f  y %.0f  facing %.0f°", START_X, START_Y, START_H);
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.addData("Ramp servo", ramp.isConnected() ? "found: goes DOWN at START" : "NOT FOUND (auto runs without it)");
            telemetry.update();
        }
        if (isStopRequested()) return;
        matchTimer.reset();
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        follower.setPose(pose(START_X, START_Y, START_H));
        ramp.up();

        try {
            runRoutine();
        } catch (ParkNow e) {
            guardNote = "PARK GUARD at " + Math.round(parkAtS) + " s: skipped from \"" + step + "\"";
        }
        park();

        while (opModeIsActive()) updateAll();
        follower.stop();
    }

    private void runRoutine() {
        shoot("1st", rpm1, false);

        step = "Path 1: to the front of the flower";
        Pose here = follower.pose();
        Pose front = pose(FRONT_X, flowerY, INTAKE_H);
        lastLeg = runPath(Paths.line(here, front).linear(here, front), LEG_TIMEOUT_S);
        step = "lining up in front of the flower";
        runFor(LINE_UP_S);

        intake.in();
        step = "Path 2: straight into the flower (intake on)";
        Pose flower = pose(FLOWER_X, flowerY, INTAKE_H);
        lastLeg = runPath(Paths.line(front, flower).constant(front), LEG_TIMEOUT_S);
        step = "at the flower: intaking";
        runFor(FLOWER_WAIT_S);

        step = "Path 3: straight back out";
        here = follower.pose();
        Pose out = pose(here.x(), flowerY, INTAKE_H);
        lastLeg = runPath(Paths.line(out, front).constant(front), LEG_TIMEOUT_S);

        step = "Path 4: curve to the shoot spot";
        here = follower.pose();
        Pose shootSpot = pose(SHOOT_X, SHOOT_Y, SHOOT_H);
        lastLeg = runPath(Paths.curve(here, pose(P4_CTRL_X, P4_CTRL_Y, SHOOT_H), shootSpot)
                .linear(here, shootSpot), LONG_LEG_TIMEOUT_S);
        intake.stop();

        shoot("2nd", rpm2, true);

        step = "Path 5: curve down the left side";
        here = follower.pose();
        Pose p5End = facing(P5_END_X, P5_END_Y, GARDEN_H, here);
        lastLeg = runPath(Paths.curve(here, pose(P5_CTRL_X, P5_CTRL_Y, GARDEN_H), p5End)
                .linear(here, p5End), LONG_LEG_TIMEOUT_S);

        step = "Path 6: to the left wall";
        here = follower.pose();
        Pose p6End = facing(P6_END_X, P6_END_Y, GARDEN_H, here);
        lastLeg = runPath(Paths.line(here, p6End).linear(here, p6End), LEG_TIMEOUT_S);

        intake.in();
        step = String.format("Path 7: into the garden SLOW (%.0f%%), intake on", gardenSpeed * 100);
        here = follower.pose();
        Pose garden = facing(GARDEN_X, GARDEN_Y, GARDEN_H, here);
        lastLeg = runPath(Paths.line(here, garden).linear(here, garden)
                .with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed)), LEG_TIMEOUT_S / gardenSpeed);
        step = "in the garden: intaking";
        runFor(GARDEN_WAIT_S);

        step = "Path 8: back to the shoot spot";
        here = follower.pose();
        Pose back = facing(SHOOT2_X, SHOOT2_Y, SHOOT2_H, here);
        lastLeg = runPath(Paths.curve(here, pose(P8_CTRL_X, P8_CTRL_Y, SHOOT2_H), back)
                .linear(here, back), LONG_LEG_TIMEOUT_S);
        intake.stop();

        shoot("3rd", rpm3, true);
    }

    private void park() {
        parking = true;
        shooter.stop();
        indexer.stop();
        intake.stop();
        if (!opModeIsActive()) return;
        step = "parking";
        Pose here = follower.pose();
        Pose parkSpot = facing(PARK_X, PARK_Y, PARK_H, here);
        String how = runPath(Paths.curve(here, pose(PARK_CTRL_X, PARK_CTRL_Y, PARK_H), parkSpot)
                .linear(here, parkSpot), PARK_TIMEOUT_S);
        step = "done (park: " + how + ")";
    }

    private Pose pose(double x, double y, double headingDeg) {
        return poseFactory.of(x, y, headingDeg);
    }

    private Pose facing(double x, double y, double headingDeg, Pose from) {
        Pose drawn = pose(x, y, headingDeg);
        double turn = drawn.heading() - from.heading();
        turn = Math.atan2(Math.sin(turn), Math.cos(turn));
        return new Pose(drawn.x(), drawn.y(), from.heading() + turn);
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
    }

    private double headingErrorDeg(double targetRad) {
        double e = targetRad - follower.pose().heading();
        return Math.toDegrees(Math.atan2(Math.sin(e), Math.cos(e)));
    }

    private void shoot(String which, double rpm, boolean align) {
        if (align) {
            alignToTag();
            step = which + " shot: stopped, short pause";
            runFor(AFTER_ALIGN_S);
        }
        activeRpm = rpm;
        step = which + " shot: shooter spinning up";
        shooter.setTargetRpm(activeRpm);
        shooter.spinUp();
        runUntil(shooter::atSpeed, SPIN_UP_MAX_S);
        runFor(GAP_SHOOTER_TO_INDEXER_S);

        step = which + " shot: indexer on";
        indexer.feed();
        runFor(GAP_INDEXER_TO_INTAKE_S);

        step = which + " shot: shooting (shooter + indexer + intake)";
        intake.in();
        runFor(feedS);

        indexer.stop();
        intake.stop();
        shooter.stop();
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
            return "stopped (wall)";
        }

        if (follower.following()) return "gave up after " + timeoutS + " s";
        return "arrived";
    }

    private void runFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        runUntil(() -> timer.seconds() >= seconds, Double.MAX_VALUE);
    }

    private void runUntil(BooleanSupplier done, double timeoutS) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !done.getAsBoolean() && timer.seconds() < timeoutS) {
            if (!parking && matchTimer.seconds() > parkAtS) throw new ParkNow();
            updateAll();
        }
    }

    private void updateAll() {
        menu.update(gamepad1);
        shooter.setTargetRpm(activeRpm);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        if (indexer.isFeeding()) indexer.feed();
        vision.update();
        targeting.update();
        shooter.update();
        follower.update();

        telemetry.addData("Step", step);
        telemetry.addData("Match clock", "%.1f s   (parks at %.0f s)", matchTimer.seconds(), parkAtS);
        if (!guardNote.isEmpty()) telemetry.addData("Guard", guardNote);
        if (!lastLeg.isEmpty()) telemetry.addData("Last path", lastLeg);
        telemetry.addData("Ramp", ramp.status());
        telemetry.addData("Shooter (POLLEN)", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.addData("Tag", targeting.hasTarget()
                ? String.format("%.1f° off", targeting.getAimErrorDeg()) : "none");
        Pose p = follower.pose();
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }
}
