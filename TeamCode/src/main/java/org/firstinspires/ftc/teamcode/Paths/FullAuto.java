package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

public abstract class FullAuto extends AutoBase {
    private static final double HEADING = 90;
    private static final double START_X = 56, START_Y = 8;
    private static final double NEAR_X = 24;
    private static final double CORNER_X = RobotConfig.WALL_GAP - 6;
    private static final double PARK_X = RobotConfig.WALL_GAP, PARK_Y = 102.3;
    private static final double PARK_CTRL_X = 14.5, PARK_CTRL_Y = 50.5;

    private static double rpm = RobotConfig.POLLEN_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;

    protected FullAuto(VisionSubsystem.Alliance alliance) {
        super(alliance);
    }

    @Override
    protected void addMenu() {
        addRpm("Shooter RPM", () -> rpm, v -> rpm = v);
        menu.number("Indexer speed", "%.0f%%", () -> indexerPercent, v -> indexerPercent = v, 5, 0, 100);
    }

    @Override
    protected Pose startPose() {
        return flipped(START_X, START_Y);
    }

    @Override
    protected double indexerPercent() {
        return indexerPercent;
    }

    @Override
    protected void runRoutine() {
        shoot("1st", rpm, 0, RobotConfig.FULL_AUTO_FEED_S);

        Pose near = flipped(NEAR_X, RobotConfig.WALL_GAP);
        Pose corner = flipped(CORNER_X, RobotConfig.WALL_GAP);
        intake.in();
        step = "to the side";
        drive(near);
        for (int i = 1; i <= RobotConfig.FULL_AUTO_SWEEPS && opModeIsActive(); i++) {
            step = "sweep " + i + "/" + RobotConfig.FULL_AUTO_SWEEPS + " -> corner";
            drive(corner);
            step = "sweep " + i + "/" + RobotConfig.FULL_AUTO_SWEEPS + " -> back";
            drive(near);
        }
        intake.stop();

        step = "back to the start spot";
        drive(startPose());
        alignToTag(RobotConfig.FLOWER_ALIGN_TRIES, RobotConfig.FLOWER_TAG_WAIT_S);
        runFor(RobotConfig.AUTO_ALIGN_SETTLE_S);
        shoot("2nd", rpm, 0, RobotConfig.FULL_AUTO_FEED_S);
    }

    @Override
    protected String park() {
        Pose here = follower.pose();
        Pose park = flipped(PARK_X, PARK_Y);
        return runPath(Paths.curve(here, flipped(PARK_CTRL_X, PARK_CTRL_Y), park).linear(here, park),
                RobotConfig.AUTO_PARK_TIMEOUT_S);
    }

    private Pose flipped(double x, double y) {
        return pose(RobotConfig.FIELD_IN - x, RobotConfig.FIELD_IN - y, HEADING + 180);
    }

    private void drive(Pose to) {
        Pose from = follower.pose();
        runPath(Paths.line(from, to).linear(from, to), RobotConfig.AUTO_LEG_TIMEOUT_S);
    }
}
