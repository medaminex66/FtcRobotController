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

@Autonomous(name = "Test: Intake Sweep", group = "Test")
public class IntakeSweepTest extends LinearOpMode {
    private static final int SWEEPS = 4;
    private static final double HEADING = 90;
    private static final double WALL_GAP = 9.0;
    private static final double NEAR_X = 24;
    private static final double CORNER_X = WALL_GAP - 6;
    private static final double LEG_TIMEOUT_MS = 3000;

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

    private Command drive(Pose from, Pose to) {
        Command follow = new CommandBuilder()
                .setStart(() -> follower.follow(Paths.line(from, to).linear(from, to)))
                .setDone(() -> !follower.following());
        return race(follow, waitMs(LEG_TIMEOUT_MS));
    }
}
