package org.firstinspires.ftc.teamcode.Paths;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

import java.util.ArrayList;
import java.util.List;

/**
 * Starts at (56, 8) facing 90°, slides LEFT along the bottom wall to the corner without turning,
 * then sweeps back and forth SWEEPS times with the intake running.
 * Points come from the visualizer screenshot (waypoint ~(24, 5.5), corner ~(2.6, 5)), pulled
 * off the walls so the robot's center stays WALL_GAP inches away from them.
 */
@Autonomous(name = "Test: Intake Sweep", group = "Test")
public class IntakeSweepTest extends LinearOpMode {

    // ---- Tune these ----
    private static final int SWEEPS = 4;              // corner-and-back trips with the intake on
    // Intakes are on the robot's LEFT and RIGHT sides. Facing 90° (up), the left intake faces the
    // corner, so the robot just slides sideways into the artifacts. No turning needed.
    private static final double HEADING = 90;
    private static final double WALL_GAP = 9.0;       // robot center to wall (half the robot's size)
    private static final double NEAR_X = 24;          // outer end of each sweep (visualizer waypoint)
    private static final double CORNER_X = WALL_GAP - 6; // corner end of each sweep: 6" past the wall gap
    private static final double LEG_TIMEOUT_MS = 3000; // give up on a leg if the robot is stuck on the wall

    private final PoseFactory poseFactory = PoseFactory.degrees();
    private final Pose start = poseFactory.of(56, 8, HEADING);
    private final Pose near = poseFactory.of(NEAR_X, WALL_GAP, HEADING);
    private final Pose corner = poseFactory.of(CORNER_X, WALL_GAP, HEADING);

    private Follower follower;
    private IntakeSubsystem intake;
    private String step = "waiting";

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        follower.setPose(start);
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            Pose p = follower.pose();
            telemetry.addData("Step", step);
            telemetry.addData("Pose", "x %.1f  y %.1f  h %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
            telemetry.addData("Intake", intake.getState());
            telemetry.update();
        }
        intake.stop();
    }

    private Command autoRoutine() {
        List<Command> steps = new ArrayList<>();
        steps.add(instant(() -> { intake.in(); step = "to the side"; }));
        steps.add(drive(start, near));
        for (int i = 1; i <= SWEEPS; i++) {
            final int n = i;
            steps.add(instant(() -> step = "sweep " + n + "/" + SWEEPS + " -> corner"));
            steps.add(drive(near, corner));
            steps.add(instant(() -> step = "sweep " + n + "/" + SWEEPS + " -> back"));
            steps.add(drive(corner, near));
        }
        steps.add(instant(() -> { intake.stop(); step = "done"; }));
        return sequential(steps.toArray(new Command[0]));
    }

    /** Drive a straight line, holding HEADING. Ends when Pedro is really done (not atParametricEnd,
     *  which fires early), or after LEG_TIMEOUT_MS if the robot is pushing against the wall. */
    private Command drive(Pose from, Pose to) {
        Command follow = new CommandBuilder()
                .setStart(() -> follower.follow(Paths.line(from, to).linear(from, to)))
                .setDone(() -> !follower.following());
        return race(follow, waitMs(LEG_TIMEOUT_MS));
    }
}
