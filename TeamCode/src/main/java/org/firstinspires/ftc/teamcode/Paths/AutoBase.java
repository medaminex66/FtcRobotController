package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RevServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

public abstract class AutoBase extends LinearOpMode {
    private static class ParkNow extends RuntimeException {
        ParkNow() { super(null, null, false, false); }
    }

    protected VisionSubsystem.Alliance alliance;
    protected ShooterSubsystem shooter;
    protected IndexerSubsystem indexer;
    protected IntakeSubsystem intake;
    protected RampSubsystem ramp;
    protected RevServoSubsystem revServo;
    protected VisionSubsystem vision;
    protected TargetingSubsystem targeting;
    protected Follower follower;
    protected final DriverMenu menu = new DriverMenu();
    protected String step = "init";

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final ElapsedTime matchTimer = new ElapsedTime();
    private boolean parking = false;
    private ShooterTune tune;

    protected AutoBase(VisionSubsystem.Alliance alliance) {
        this.alliance = alliance;
    }

    protected abstract void addMenu();

    protected abstract Pose startPose();

    protected abstract double indexerPercent();

    protected abstract void runRoutine();

    protected abstract String park();

    protected double parkAtS() {
        return Double.MAX_VALUE;
    }

    protected void setServosAtStart() {
        ramp.hold();
        revServo.hold();
    }

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new ShooterSubsystem(hardwareMap);
        tune = ShooterTune.load(ShooterTune.Piece.POLLEN);
        shooter.setGains(tune.gains);
        shooter.setShotDrop(tune.shotDrop);
        indexer = new IndexerSubsystem(hardwareMap);
        indexer.useAutoJamWait();
        intake = new IntakeSubsystem(hardwareMap);
        ramp = new RampSubsystem(hardwareMap);
        revServo = new RevServoSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        follower = Constants.create(hardwareMap);
        addMenu();

        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            Pose start = startPose();
            telemetry.addData("Place robot at", "x %.1f  y %.1f  facing %.0f°",
                    start.x(), start.y(), Math.toDegrees(start.heading()));
            telemetry.addData(alliance + " tag", vision.hasTarget() ? "seen" : "not seen");
            menu.show(telemetry);
            telemetry.update();
        }
        if (isStopRequested()) return;
        matchTimer.reset();
        setServosAtStart();
        vision.setAlliance(alliance);
        follower.setPose(startPose());

        try {
            runRoutine();
        } catch (ParkNow e) {
            step = "out of time";
        }
        parking = true;
        stopFeeding();
        shooter.stop();
        if (opModeIsActive()) {
            step = "parking";
            step = "done (park: " + park() + ")";
        }
        while (opModeIsActive()) updateAll();
        follower.stop();
    }

    protected void addRpm(String name, DoubleSupplier get, DoubleConsumer set) {
        menu.number(name, "%.0f", get, set, RobotConfig.AUTO_RPM_STEP, 0, RobotConfig.SHOOTER_MAX_RPM);
    }

    protected Pose pose(double x, double y, double headingDeg) {
        return poseFactory.of(x, y, headingDeg);
    }

    protected Pose facing(double x, double y, double headingDeg, Pose from) {
        Pose drawn = pose(x, y, headingDeg);
        return new Pose(drawn.x(), drawn.y(), from.heading() + wrap(drawn.heading() - from.heading()));
    }

    private static double wrap(double rad) {
        return Math.atan2(Math.sin(rad), Math.cos(rad));
    }

    protected void alignToTag(int tries, double tagWaitS) {
        for (int i = 1; i <= tries && opModeIsActive(); i++) {
            step = "aligning " + i + "/" + tries + ": looking for tag";
            runFor(RobotConfig.AUTO_ALIGN_SETTLE_S);
            runUntil(targeting::hasTarget, tagWaitS);
            if (!targeting.hasTarget()) {
                step = "aligning: no tag, shooting from here";
                break;
            }
            double errDeg = targeting.getAimErrorDeg();
            if (Math.abs(errDeg) < RobotConfig.AIM_TOLERANCE_DEG) break;

            Pose p = follower.pose();
            double targetRad = p.heading() - Math.toRadians(errDeg);
            step = String.format("aligning %d/%d: turning %.1f°", i, tries, -errDeg);
            turnTo(new Pose(p.x(), p.y(), targetRad), RobotConfig.AUTO_ALIGN_TURN_TIMEOUT_S);
        }
        follower.stop();
    }

    protected void turnTo(Pose target, double timeoutS) {
        follower.hold(target);
        runUntil(() -> Math.abs(Math.toDegrees(wrap(target.heading() - follower.pose().heading())))
                < RobotConfig.AIM_TOLERANCE_DEG, timeoutS);
    }

    protected void spinUp(double rpm) {
        shooter.setTargetRpm(rpm + tune.trim);
        shooter.spinUp();
    }

    protected void shoot(String which, double rpm, double gapS, double feedS) {
        step = which + " shot: shooter spinning up";
        spinUp(rpm);
        runUntil(shooter::atSpeed, RobotConfig.AUTO_SPIN_UP_MAX_S);
        runFor(gapS);

        int start = shooter.getShots();
        step = which + " shot: indexer on";
        indexer.feed();
        runFor(gapS);

        intake.in();
        runUntil(() -> {
            step = String.format("%s shot: shots %d/%d", which, shooter.getShots() - start, RobotConfig.AUTO_SHOTS);
            return shooter.getShots() - start >= RobotConfig.AUTO_SHOTS;
        }, feedS);
        if (shooter.getShots() - start >= RobotConfig.AUTO_SHOTS) runFor(RobotConfig.AUTO_AFTER_LAST_SHOT_S);
        stopFeeding();
    }

    private void stopFeeding() {
        indexer.stop();
        intake.stop();
    }

    protected String runPath(Path path, double timeoutS) {
        return runPath(path, timeoutS, null, null);
    }

    protected String runPath(Path path, double timeoutS, Runnable duringPath, Pose wall) {
        follower.follow(path);
        ElapsedTime legTimer = new ElapsedTime();
        ElapsedTime windowTimer = new ElapsedTime();
        Pose[] last = { follower.pose() };
        boolean[] close = { false }, stalled = { false };
        runUntil(() -> {
            if (duringPath != null) duringPath.run();
            if (!follower.following()) return true;
            Pose p = follower.pose();
            close[0] = wall != null && distance(wall, p) <= RobotConfig.AUTO_WALL_CLOSE_IN;
            if (close[0]) return true;
            if (windowTimer.seconds() < RobotConfig.AUTO_STALL_WINDOW_S) return false;
            double moved = distance(p, last[0]) + 8 * Math.abs(wrap(p.heading() - last[0].heading()));
            last[0] = p;
            windowTimer.reset();
            stalled[0] = legTimer.seconds() > RobotConfig.AUTO_STALL_GRACE_S && moved < RobotConfig.AUTO_STALL_MIN_IN;
            return stalled[0];
        }, timeoutS);
        if (close[0]) return "at the wall";
        if (stalled[0]) {
            follower.stop();
            return "stopped (wall)";
        }
        return follower.following() ? "gave up after " + timeoutS + " s" : "arrived";
    }

    protected static double distance(Pose a, Pose b) {
        return Math.hypot(a.x() - b.x(), a.y() - b.y());
    }

    protected void runFor(double seconds) {
        ElapsedTime timer = new ElapsedTime();
        runUntil(() -> timer.seconds() >= seconds, Double.MAX_VALUE);
    }

    protected void runUntil(BooleanSupplier done, double timeoutS) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && !done.getAsBoolean() && timer.seconds() < timeoutS) {
            if (!parking && matchTimer.seconds() > parkAtS()) throw new ParkNow();
            updateAll();
        }
    }

    protected void everyLoop() {
    }

    private void updateAll() {
        menu.update(gamepad1);
        everyLoop();
        indexer.setSpeed(indexerPercent());
        if (indexer.isFeeding()) indexer.feed();
        vision.update();
        targeting.update();
        shooter.update();
        follower.update();

        telemetry.addData("Step", step);
        telemetry.addData("RPM", "%.0f   L %.0f   R %.0f", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm());
        telemetry.update();
    }
}
