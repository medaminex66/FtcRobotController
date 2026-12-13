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

public abstract class NewOptimized2TipPath extends LinearOpMode {
    private static final double WALL_GAP = 9.0;
    private static final double START_X = 56, START_Y = 8, START_H = 90;
    private static final double GARDEN_X = WALL_GAP - 3, GARDEN_Y = WALL_GAP - 3, GARDEN_H = 120;
    private static final double V2_WALL_X = WALL_GAP - 2, V2_WALL_Y = 27.52;
    private static final double V2_GARDEN_X = WALL_GAP - 2, V2_GARDEN_Y = WALL_GAP - 2, V2_H = 180;
    private static final double V2_GARDEN_TIMEOUT_S = 3.0;
    private static final double V2_SHOOT_X = 53.45, V2_SHOOT_Y = 130.11;
    private static final double V2_SHOOT2_X = 52.19, V2_SHOOT2_Y = 128.91;
    private static final double V2_C1_X = 19.49, V2_C1_Y = 60.67;
    private static final double P2_C1_X = 40.33, P2_C1_Y = 56.79;
    private static final double P2_C2_X = 13.02, P2_C2_Y = 122.46;
    private static final double SHOOT_X = 65.78, SHOOT_Y = 130.99, SHOOT_H = -99;
    private static final double P3_X = 46.22, P3_Y = 118.43;
    private static final double P4_X = 46.30, P4_Y = 137.40;
    private static final double P5_X = 46.39, P5_Y = 108.79;
    private static final double PICKUP_H = 0;
    private static final double SHOOT2_X = 64.80, SHOOT2_Y = 130.69, SHOOT2_H = -109;
    private static final double PARK_X = WALL_GAP, PARK_Y = 99.06, PARK_H = 0;
    private static final double V2_PARK_X = 6.00, V2_PARK_Y = 118.26;

    private static final double SPIN_UP_MAX_S = 3.0;
    private static final double AFTER_ALIGN_S = 0.3;
    private static final double GAP_SHOOTER_TO_INDEXER_S = 0.3;
    private static final double GAP_INDEXER_TO_INTAKE_S = 0.3;
    private static final double GARDEN_WAIT_S = 1.0;
    private static final double PICKUP_WAIT_S = 1.0;
    private static final double LEG_TIMEOUT_S = 3.0;
    private static final double LONG_LEG_TIMEOUT_S = 5.0;
    private static final double PARK_TIMEOUT_S = 5.0;

    private static final double STALL_WINDOW_S = 0.2;
    private static final double STALL_MIN_IN = 0.4;
    private static final double STALL_GRACE_S = 0.4;
    private static final double WALL_CLOSE_IN = 3.5;

    private static final double ALIGN_TOL_DEG = RobotConfig.AIM_TOLERANCE_DEG;
    private static final double ALIGN_TURN_TIMEOUT_S = 1.0;
    private static final double TAG_WAIT_S = 0.3;
    private static final double SETTLE_S = 0.15;

    private static double rpm1 = RobotConfig.POLLEN_AUTO_RPM;
    private static final double TOP_SPOT_RPM_BOOST = 50;
    private static double rpm2 = RobotConfig.POLLEN_AUTO_RPM + TOP_SPOT_RPM_BOOST;
    private static double rpm3 = RobotConfig.POLLEN_AUTO_RPM + TOP_SPOT_RPM_BOOST;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static double feedS = 2.0;
    private static double preSpinIn = 30;
    private static int alignTries = 1;
    private static double parkAtS = 26.0;
    private static double gardenSpeed = 0.5;
    private static double rampDelayS = 0.5;
    private static boolean rampUpInPath2 = true;
    private static final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();
    private static final double RPM_STEP = 10;

    private static class ParkNow extends RuntimeException {
        ParkNow() { super(null, null, false, false); }
    }

    private final VisionSubsystem.Alliance alliance;
    private final boolean v2;

    protected NewOptimized2TipPath(VisionSubsystem.Alliance alliance) {
        this(alliance, false);
    }

    protected NewOptimized2TipPath(VisionSubsystem.Alliance alliance, boolean v2) {
        this.alliance = alliance;
        this.v2 = v2;
    }

    private String pathName(int v1Number) {
        return "Path " + (v2 ? v1Number + 1 : v1Number);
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

        menu.add("RPM 1st shot (start)", () -> String.format("%.0f", rpm1),
                        () -> rpm1 = Range.clip(rpm1 + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> rpm1 = Range.clip(rpm1 - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("RPM 2nd shot (after garden)", () -> String.format("%.0f", rpm2),
                        () -> rpm2 = Range.clip(rpm2 + RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> rpm2 = Range.clip(rpm2 - RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("RPM 3rd shot (after top pickup)", () -> String.format("%.0f", rpm3),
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
            .add("Ramp in the curve to shoot", () -> rampUpInPath2 ? "UP" : "DOWN",
                        () -> rampUpInPath2 = !rampUpInPath2,
                        () -> rampUpInPath2 = !rampUpInPath2)
            .add("Ramp moves after Path 2 starts", () -> String.format("%.1f s", rampDelayS),
                        () -> rampDelayS = Range.clip(rampDelayS + 0.1, 0, 3),
                        () -> rampDelayS = Range.clip(rampDelayS - 0.1, 0, 3))
            .add("Pre-spin shooter before spot", () -> preSpinIn <= 0 ? "OFF" : String.format("%.0f in", preSpinIn),
                        () -> preSpinIn = Range.clip(preSpinIn + 5, 0, 80),
                        () -> preSpinIn = Range.clip(preSpinIn - 5, 0, 80))
            .add("Align tries", () -> String.valueOf(alignTries),
                        () -> alignTries = Math.min(alignTries + 1, 3),
                        () -> alignTries = Math.max(alignTries - 1, 1))
            .add("Park at (match clock)", () -> String.format("%.0f s", parkAtS),
                        () -> parkAtS = Range.clip(parkAtS + 1, 10, 30),
                        () -> parkAtS = Range.clip(parkAtS - 1, 10, 30));
        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            menu.show(telemetry);
            telemetry.addLine();
            telemetry.addData("Version", v2 ? "v2 (to the left wall, then slow down into the garden)" : "v1 (slow straight into the garden corner)");
            telemetry.addData("Alliance", alliance + " tag (path is the same for both)");
            telemetry.addData("Place robot at", "x %.0f  y %.0f  facing %.0f°", START_X, START_Y, START_H);
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.addData("Ramp servo", ramp.isConnected() ? "found: not moved until Path 2" : "NOT FOUND (auto runs without it)");
            telemetry.update();
        }
        if (isStopRequested()) return;
        matchTimer.reset();
        vision.setAlliance(alliance);
        indexer.adjustSpeed(indexerPercent - indexer.getSpeedPercent());
        follower.setPose(pose(START_X, START_Y, START_H));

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

        Pose here;
        if (v2) {
            step = "Path 1: to the left wall";
            here = follower.pose();
            Pose wall = facing(V2_WALL_X, V2_WALL_Y, V2_H, here);
            lastLeg = runPath(Paths.line(here, wall).linear(here, wall), LEG_TIMEOUT_S, null, wall, WALL_CLOSE_IN);
            intake.in();
            step = String.format("Path 2: down into the garden SLOW (%.0f%%), intake on", gardenSpeed * 100);
            here = follower.pose();
            Pose garden = facing(V2_GARDEN_X, V2_GARDEN_Y, V2_H, wall);
            lastLeg = runPath(Paths.line(here, garden).constant(garden)
                    .with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed)), V2_GARDEN_TIMEOUT_S, null, garden, WALL_CLOSE_IN);
        } else {
            intake.in();
            step = String.format("Path 1: into the garden SLOW (%.0f%%), intake on", gardenSpeed * 100);
            here = follower.pose();
            Pose garden = facing(GARDEN_X, GARDEN_Y, GARDEN_H, here);
            lastLeg = runPath(Paths.line(here, garden).linear(here, garden)
                    .with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed)), LONG_LEG_TIMEOUT_S / gardenSpeed, null);
        }
        step = "in the garden: intaking";
        runFor(GARDEN_WAIT_S);

        step = pathName(2) + ": curve to the shooting spot";
        here = follower.pose();
        Pose shootSpot = facing(v2 ? V2_SHOOT_X : SHOOT_X, v2 ? V2_SHOOT_Y : SHOOT_Y, SHOOT_H, here);
        ElapsedTime p2Timer = new ElapsedTime();
        boolean[] rampDone = { false };
        lastLeg = runPath(Paths.curve(here, v2 ? pose(V2_C1_X, V2_C1_Y, SHOOT_H) : pose(P2_C1_X, P2_C1_Y, SHOOT_H), pose(P2_C2_X, P2_C2_Y, SHOOT_H),
                shootSpot).linear(here, shootSpot), LONG_LEG_TIMEOUT_S, () -> {
                    if (!rampDone[0] && p2Timer.seconds() >= rampDelayS) {
                        moveRampForPath2();
                        rampDone[0] = true;
                    }
                    preSpin(shootSpot, rpm2);
                });
        if (!rampDone[0]) moveRampForPath2();
        intake.stop();

        shoot("2nd", rpm2, true);

        step = pathName(3) + ": below the top-wall pickup";
        here = follower.pose();
        Pose p3 = facing(P3_X, P3_Y, PICKUP_H, here);
        lastLeg = runPath(Paths.line(here, p3).linear(here, p3), LEG_TIMEOUT_S, null);

        intake.in();
        step = pathName(4) + ": straight up into the pickup (intake on)";
        here = follower.pose();
        Pose p4 = pose(P4_X, P4_Y, PICKUP_H);
        lastLeg = runPath(Paths.line(here, p4).constant(p4), LEG_TIMEOUT_S, null, p4, WALL_CLOSE_IN);
        step = "at the top-wall pickup: intaking";
        runFor(PICKUP_WAIT_S);

        step = pathName(5) + ": straight back down";
        here = follower.pose();
        Pose p5 = pose(P5_X, P5_Y, PICKUP_H);
        lastLeg = runPath(Paths.line(here, p5).constant(p5), LEG_TIMEOUT_S, null);

        step = pathName(6) + ": to the shooting spot";
        here = follower.pose();
        Pose shoot2 = facing(v2 ? V2_SHOOT2_X : SHOOT2_X, v2 ? V2_SHOOT2_Y : SHOOT2_Y, SHOOT2_H, here);
        lastLeg = runPath(Paths.line(here, shoot2).linear(here, shoot2), LEG_TIMEOUT_S, () -> preSpin(shoot2, rpm3));
        intake.stop();

        shoot("3rd", rpm3, true);
    }

    private void moveRampForPath2() {
        if (rampUpInPath2) ramp.up(); else ramp.down();
    }

    private void preSpin(Pose spot, double rpm) {
        if (preSpinIn <= 0 || shooter.isSpinning()) return;
        Pose p = follower.pose();
        if (Math.hypot(spot.x() - p.x(), spot.y() - p.y()) <= preSpinIn) {
            activeRpm = rpm;
            shooter.setTargetRpm(rpm);
            shooter.spinUp();
        }
    }

    private void park() {
        parking = true;
        shooter.stop();
        indexer.stop();
        intake.stop();
        if (!opModeIsActive()) return;
        step = pathName(7) + ": parking";
        Pose here = follower.pose();
        Pose parkSpot = facing(v2 ? V2_PARK_X : PARK_X, v2 ? V2_PARK_Y : PARK_Y, PARK_H, here);
        String how = runPath(Paths.line(here, parkSpot).linear(here, parkSpot), PARK_TIMEOUT_S, null);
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
        for (int i = 1; i <= alignTries && opModeIsActive(); i++) {
            step = "aligning " + i + "/" + alignTries + ": looking for tag";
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
            step = String.format("aligning %d/%d: turning %.1f°", i, alignTries, -errDeg);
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

    private String runPath(Path path, double timeoutS, Runnable duringPath) {
        return runPath(path, timeoutS, duringPath, null, 0);
    }

    private String runPath(Path path, double timeoutS, Runnable duringPath, Pose target, double closeIn) {
        follower.follow(path);
        boolean[] close = { false };
        ElapsedTime legTimer = new ElapsedTime();
        ElapsedTime windowTimer = new ElapsedTime();
        Pose[] last = { follower.pose() };
        boolean[] hitWall = { false };
        runUntil(() -> {
            if (duringPath != null) duringPath.run();
            if (!follower.following()) return true;
            if (target != null) {
                Pose c = follower.pose();
                if (Math.hypot(target.x() - c.x(), target.y() - c.y()) <= closeIn) {
                    close[0] = true;
                    return true;
                }
            }
            if (windowTimer.seconds() < STALL_WINDOW_S) return false;
            Pose p = follower.pose();
            double dh = Math.atan2(Math.sin(p.heading() - last[0].heading()), Math.cos(p.heading() - last[0].heading()));
            double moved = Math.hypot(p.x() - last[0].x(), p.y() - last[0].y()) + 8 * Math.abs(dh);
            last[0] = p;
            windowTimer.reset();
            if (legTimer.seconds() > STALL_GRACE_S && moved < STALL_MIN_IN) hitWall[0] = true;
            return hitWall[0];
        }, timeoutS);
        if (close[0]) return "at the wall";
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
