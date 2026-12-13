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

@Disabled
@Autonomous(name = "Old: AutoPath (shoot + corner)", group = "Old")
public class OldAutoPath extends LinearOpMode {

    private static final double PATH1_TIMEOUT_S = 2.0;
    private static final double PATH2_TIMEOUT_S = 3.0;
    private static final double PATH3_TIMEOUT_S = 3.0;
    private static final double AIM_SETTLE_S = 0.25;
    private static final double AIM_STILL_DEG_PER_S = 15;

    private VisionSubsystem.Alliance alliance = VisionSubsystem.Alliance.RED;
    private boolean pollen = false;
    private int spot = 1;
    private double rpmTrim = 0;
    private boolean useDistanceRpm = false;
    private double aimTimeS = 0.5;
    private double spinUpS = 2.0;
    private double feedS = 6.0;
    private double intakeS = 5.0;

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
    private static final double WALL_GAP = 9.0;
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

        follower.setPose(start);
        vision.setAlliance(alliance);
        shooter.setTargetRpm(shotRpm());

        step = "path 1";
        drive(path1(), PATH1_TIMEOUT_S);
        aimAtTag();
        shoot(false);

        step = "path 2 + intake";
        intake.reverse();
        ElapsedTime intakeTimer = new ElapsedTime();
        drive(path2(), PATH2_TIMEOUT_S);
        runUntil(() -> intakeTimer.seconds() >= intakeS, intakeS);
        intake.stop();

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

    private void drive(Path path, double timeoutS) {
        follower.follow(path);
        runUntil(() -> !follower.following(), timeoutS);
        if (follower.following()) {
            follower.hold(follower.pose());
        }
    }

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
        if (withIntake) intake.reverse();
        runFor(feedS);

        indexer.stop();
        intake.stop();
        shooter.stop();
    }

    private void aimAtTag() {
        step = "aiming";
        aimStatus = "...";
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime aimedTimer = new ElapsedTime();
        boolean wasAimed = false;
        Pose base = follower.pose();
        double targetHeading = Double.NaN;

        while (opModeIsActive() && timer.seconds() < aimTimeS) {
            updateAll();
            boolean still = Math.abs(follower.velocity().omega) < Math.toRadians(AIM_STILL_DEG_PER_S);
            if (!targeting.hasTarget() || !still) {
                wasAimed = false;
                continue;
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
                targetHeading = follower.pose().heading() - Math.toRadians(targeting.getAimErrorDeg());
                follower.hold(base.withHeading(targetHeading));
            }
        }
        if (!aimStatus.equals("YES")) aimStatus = "NO (timed out, shooting anyway)";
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
