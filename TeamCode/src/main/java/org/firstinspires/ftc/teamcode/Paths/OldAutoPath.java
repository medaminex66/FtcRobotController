package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.util.function.BooleanSupplier;

@Disabled  // old: made before the robot's front was turned 90°
@Autonomous(name = "Old: AutoPath (shoot + corner)", group = "Old")
public class OldAutoPath extends LinearOpMode {

    private static final double PATH1_TIMEOUT_S = 2.0;
    private static final double PATH2_TIMEOUT_S = 3.0;
    private static final double PATH3_TIMEOUT_S = 3.0;
    private static final double AIM_SETTLE_S = 0.25;   // must stay aimed this long
    private static final double AIM_STILL_DEG_PER_S = 15; // "not rotating" = slower than this

    // ---- Defaults for the INIT settings menu (change them on the Driver Hub) ----
    private VisionSubsystem.Alliance alliance = VisionSubsystem.Alliance.RED;
    private boolean pollen = false;     // false = NECTAR
    private int spot = 1;               // 0 close, 1 middle, 2 far
    private double rpmTrim = 0;
    private boolean useDistanceRpm = false; // true = RPM from the Limelight distance curve
    private double aimTimeS = 0.5;      // give up aiming and shoot anyway after this
    private double spinUpS = 2.0;
    private double feedS = 6.0;
    private double intakeS = 5.0;       // intake time during path 2 (minimum)

    private Follower follower;
    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final DriverMenu menu = new DriverMenu();

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(55.9831, 24.6091, 90);
    // Pedro poses are the robot's CENTER, so the center can't get closer to a wall than
    // half the robot's size. 9" = half of an 18" robot; lower it if your robot is smaller.
    // (The visualizer points were at y ~4 and x ~1, i.e. inside the walls.)
    private static final double WALL_GAP = 9.0;
    // Heading 0 = already square to the wall when path 2 ends, so path 3 needs no turn.
    private final Pose point2 = poseFactory.of(23.6609, WALL_GAP, 0);
    private final Pose point2Control1 = poseFactory.of(27.8145, 30.8289, 0);
    private final Pose point3 = poseFactory.of(WALL_GAP, WALL_GAP, -0.0309);
    private final Pose point4 = poseFactory.of(23.2758, WALL_GAP, -179.9908);
    private final Pose point5 = poseFactory.of(WALL_GAP, WALL_GAP, -0.7298);
    private final Pose point6 = poseFactory.of(22.8524, WALL_GAP, 178.6313);
    private final Pose point7 = poseFactory.of(WALL_GAP, WALL_GAP, 1.3253);
    private final Pose point8 = poseFactory.of(40.2767, 117.8348, -83.1473);
    private final Pose point8Control1 = poseFactory.of(46.3156, 67.5848, 0);

    private String step = "init";
    private String aimStatus = "-";

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        shooter = new ShooterSubsystem(hardwareMap);
        indexer = new IndexerSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);

        buildMenu();
        while (opModeInInit()) {
            menu.update(gamepad1);
            vision.setAlliance(alliance);
            vision.update();
            menu.show(telemetry);
            telemetry.addLine();
            telemetry.addData("Shot RPM", "%.0f", shotRpm());
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // Re-zero on START, in case the robot was moved or bumped while sitting in INIT.
        follower.setPose(start);
        vision.setAlliance(alliance);
        shooter.setTargetRpm(shotRpm());

        // ---- 1. Path 1, then shoot ----
        step = "path 1";
        drive(path1(), PATH1_TIMEOUT_S);
        aimAtTag();
        shoot(false);

        // ---- 2. Path 2 with the intake running ----
        //    Intake runs for at least intakeS, and keeps going until path 2 is finished.
        step = "path 2 + intake";
        intake.reverse(); // in() spins the wrong way for this auto
        ElapsedTime intakeTimer = new ElapsedTime();
        drive(path2(), PATH2_TIMEOUT_S);
        runUntil(() -> intakeTimer.seconds() >= intakeS, intakeS);
        intake.stop();

        // ---- 3. Path 3, then shoot with indexer + intake ----
        step = "path 3";
        drive(path3(), PATH3_TIMEOUT_S);
        aimAtTag();
        shoot(true);

        step = "done";
        while (opModeIsActive()) updateAll();
    }

    private void buildMenu() {
        double rpmStep = RobotConfig.SHOOTER_RPM_STEP;
        menu.add("Alliance", () -> alliance.name(),
                        this::toggleAlliance, this::toggleAlliance)
            .add("Piece", () -> pollen ? "POLLEN" : "NECTAR",
                        () -> pollen = !pollen, () -> pollen = !pollen)
            .add("Shot RPM from", () -> useDistanceRpm ? "DISTANCE curve" : "SPOT",
                        () -> useDistanceRpm = !useDistanceRpm, () -> useDistanceRpm = !useDistanceRpm)
            .add("Shot spot", () -> RobotConfig.SPOT_NAMES[spot],
                        () -> spot = (spot + 1) % 3, () -> spot = (spot + 2) % 3)
            .add("RPM trim", () -> String.format("%+.0f", rpmTrim),
                        () -> rpmTrim += rpmStep, () -> rpmTrim -= rpmStep)
            .add("Indexer speed", () -> String.format("%.0f%%", indexer.getSpeedPercent()),
                        () -> indexer.adjustSpeed(RobotConfig.INDEX_SPEED_STEP),
                        () -> indexer.adjustSpeed(-RobotConfig.INDEX_SPEED_STEP))
            .add("Intake speed", () -> String.format("%.0f%%", intake.getSpeedPercent()),
                        () -> intake.adjustSpeed(10), () -> intake.adjustSpeed(-10))
            .add("Aim time limit", () -> secs(aimTimeS),
                        () -> aimTimeS = step(aimTimeS, 0.25), () -> aimTimeS = step(aimTimeS, -0.25))
            .add("Spin-up time", () -> secs(spinUpS),
                        () -> spinUpS = step(spinUpS, 0.25), () -> spinUpS = step(spinUpS, -0.25))
            .add("Feed time", () -> secs(feedS),
                        () -> feedS = step(feedS, 0.5), () -> feedS = step(feedS, -0.5))
            .add("Intake time (path 2)", () -> secs(intakeS),
                        () -> intakeS = step(intakeS, 0.5), () -> intakeS = step(intakeS, -0.5));
    }

    private void toggleAlliance() {
        alliance = alliance == VisionSubsystem.Alliance.RED
                ? VisionSubsystem.Alliance.BLUE : VisionSubsystem.Alliance.RED;
    }

    private static double step(double value, double delta) {
        return Range.clip(value + delta, 0, 15);
    }

    private static String secs(double s) {
        return String.format("%.2f s", s);
    }

    private double shotRpm() {
        double base = (pollen ? RobotConfig.POLLEN_SPOT_RPMS : RobotConfig.NECTAR_SPOT_RPMS)[spot];
        return base + rpmTrim;
    }

    /**
     * Follows a path and waits until Pedro says it's finished. Pedro then holds the
     * path's END pose by itself, so we don't touch it.
     * (atParametricEnd() fires while the robot is still moving; holding the pose it had
     * at that moment made it overshoot and then lurch back.)
     */
    private void drive(Path path, double timeoutS) {
        follower.follow(path);
        runUntil(() -> !follower.following(), timeoutS);
        if (follower.following()) {
            // Timed out (blocked or pushing on a wall): stop pushing, hold where we are.
            follower.hold(follower.pose());
        }
    }

    /** Spin up the shooter, then feed. withIntake = also run the intake while feeding. */
    private void shoot(boolean withIntake) {
        step = "spinning up";
        double rpm = shotRpm();
        if (useDistanceRpm && targeting.hasTarget()) {
            rpm = DistanceRpm.rpmFor(targeting.getDistanceIn()) + rpmTrim;
        }
        shooter.setTargetRpm(rpm);
        shooter.spinUp();
        runFor(spinUpS);

        step = withIntake ? "shooting (indexer + intake)" : "shooting";
        indexer.feed();
        if (withIntake) intake.reverse(); // same direction as path 2 intaking
        runFor(feedS);

        indexer.stop();
        intake.stop();
        shooter.stop();
    }

    /**
     * Turns in place until the tag is centered, holding x/y with Pedro.
     *
     * The Limelight angle lags behind the robot, so we only pick a new target heading
     * while the robot is (almost) not rotating. Re-aiming every loop while it's still
     * swinging made it overshoot and wobble back and forth.
     */
    private void aimAtTag() {
        step = "aiming";
        aimStatus = "...";
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime aimedTimer = new ElapsedTime();
        boolean wasAimed = false;
        Pose base = follower.pose();          // keep x/y from where aiming started
        double targetHeading = Double.NaN;    // NaN = no target picked yet

        while (opModeIsActive() && timer.seconds() < aimTimeS) {
            updateAll();
            boolean still = Math.abs(follower.velocity().omega) < Math.toRadians(AIM_STILL_DEG_PER_S);
            if (!targeting.hasTarget() || !still) {
                wasAimed = false;
                continue; // keep holding the last target while turning / tag hidden
            }

            if (targeting.isAimed()) {
                if (!wasAimed) aimedTimer.reset();
                wasAimed = true;
                if (aimedTimer.seconds() >= AIM_SETTLE_S) {
                    aimStatus = "YES";
                    break;
                }
            } else {
                wasAimed = false;
                // Tag to the right (positive error) -> turn clockwise -> heading goes down.
                targetHeading = follower.pose().heading() - Math.toRadians(targeting.getAimErrorDeg());
                follower.hold(base.withHeading(targetHeading));
            }
        }
        if (!aimStatus.equals("YES")) aimStatus = "NO (timed out, shooting anyway)";
        // Keep turning to the last target while the shooter spins up (if we have one).
        follower.hold(Double.isNaN(targetHeading) ? follower.pose() : base.withHeading(targetHeading));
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
        follower.update();
        vision.update();
        targeting.update();
        shooter.update();

        Pose p = follower.pose();
        telemetry.addData("Step", step);
        telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Tag", vision.hasTarget()
                ? String.format("%s  err %.1f°", vision.cellName(), targeting.getAimErrorDeg())
                : "none");
        telemetry.addData("Last aim", aimStatus);
        telemetry.addData("Shooter", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.update();
    }
    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    /**
     * Turns smoothly from 90° to 0° during the whole curve, while the robot is still far
     * from the wall. (reverseTangent made it snap ~100° at the start of this path, then
     * snap another ~80° at the start of path 3 right next to the wall, where a turning
     * robot's corners stick out past its sides and scrape the wall.)
     */
    public Path path2() {
        return Paths.curve(path1, point2Control1, point2).linear(path1, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).reverseTangent();
    }

    public Path path7() {
        return Paths.line(point6, point7).reverseTangent();
    }

    public Path path8() {
        return Paths.curve(point7, point8Control1, point8).reverseTangent();
    }
}
