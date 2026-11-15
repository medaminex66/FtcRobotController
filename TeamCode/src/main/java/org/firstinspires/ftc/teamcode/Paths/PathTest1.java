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

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.util.function.BooleanSupplier;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class PathTest1 extends LinearOpMode {

    private static final VisionSubsystem.Alliance ALLIANCE = VisionSubsystem.Alliance.RED;
    private static final double SHOT_RPM = RobotConfig.NECTAR_SPOT_RPMS[1];
    private static final double PATH_TIMEOUT_S = 2.0;
    private static final double AIM_TIMEOUT_S = 0.5;
    private static final double AIM_SETTLE_S = 0.25;
    private static final double SPIN_UP_S = 2.0;
    private static final double FEED_S = 6.0;
    private static final double PATH2_TIMEOUT_S = 3.0;
    private static final double INTAKE_S = 5.0;

    private Follower follower;
    private ShooterSubsystem shooter;
    private IndexerSubsystem indexer;
    private IntakeSubsystem intake;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(60.2202, 8.993, 90);
    private final Pose path1 = poseFactory.of(60.2113, 24.2022, 90);
    private final Pose point2Start = poseFactory.of(60.2113, 24.2022, 0);
    private final Pose point2 = poseFactory.of(8.2364, 9.3404, -90);
    private final Pose point2Control1 = poseFactory.of(44.5225, 4.8865, 0);

    private String step = "init";
    private boolean aimed = false;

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
        vision.setAlliance(ALLIANCE);
        targeting = new TargetingSubsystem(vision);
        shooter.setTargetRpm(SHOT_RPM);

        while (opModeInInit()) {
            vision.update();
            telemetry.addData("Alliance", ALLIANCE);
            telemetry.addData("Shot", "NECTAR middle = %.0f rpm", SHOT_RPM);
            telemetry.addData("Tag", vision.hasTarget() ? vision.cellName() : "none");
            telemetry.update();
        }
        if (isStopRequested()) return;

        // 1. Drive the path
        step = "driving";
        follower.follow(path1());
        runUntil(follower::atParametricEnd, PATH_TIMEOUT_S);
        follower.hold(follower.pose());

        // 2. Turn to face the tag
        step = "aiming";
        aimAtTag();

        // 3. Spin up the shooter for 2 s
        step = "spinning up";
        shooter.spinUp();
        runFor(SPIN_UP_S);

        // 4. Feed with the indexer for 6 s (shooter keeps spinning)
        step = "shooting";
        indexer.feed();
        runFor(FEED_S);

        indexer.stop();
        shooter.stop();

        // 5. Follow path 2 with the intake running.
        //    Intake runs for at least 5 s, and keeps going until path 2 is finished.
        step = "path 2 + intake";
        intake.reverse(); // in() spins the wrong way for this auto
        ElapsedTime intakeTimer = new ElapsedTime();
        follower.follow(path2());
        runUntil(follower::atParametricEnd, PATH2_TIMEOUT_S);
        follower.hold(follower.pose());
        runUntil(() -> intakeTimer.seconds() >= INTAKE_S, INTAKE_S);
        intake.stop();

        // 7. Done
        step = "done";
        while (opModeIsActive()) updateAll();
    }

    /** Turns in place until the tag is centered, holding x/y with Pedro. */
    private void aimAtTag() {
        ElapsedTime timer = new ElapsedTime();
        ElapsedTime aimedTimer = new ElapsedTime();
        boolean wasAimed = false;

        while (opModeIsActive() && timer.seconds() < AIM_TIMEOUT_S) {
            updateAll();
            if (!targeting.hasTarget()) {
                wasAimed = false;
                continue;
            }
            // Tag to the right (positive error) -> turn clockwise -> heading goes down.
            Pose now = follower.pose();
            double targetHeading = now.heading() - Math.toRadians(targeting.getAimErrorDeg());
            follower.hold(now.withHeading(targetHeading));

            if (targeting.isAimed()) {
                if (!wasAimed) aimedTimer.reset();
                wasAimed = true;
                if (aimedTimer.seconds() >= AIM_SETTLE_S) {
                    aimed = true;
                    break;
                }
            } else {
                wasAimed = false;
            }
        }
        // Hold whatever heading we ended on while shooting.
        follower.hold(follower.pose());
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
        String aimText = aimed ? "YES"
                : step.equals("driving") ? "-"
                : step.equals("aiming") ? "..." : "NO (timed out, shooting anyway)";
        telemetry.addData("Aimed", aimText);
        telemetry.addData("Shooter", "target %.0f  L %.0f / R %.0f  %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.update();
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }
}
