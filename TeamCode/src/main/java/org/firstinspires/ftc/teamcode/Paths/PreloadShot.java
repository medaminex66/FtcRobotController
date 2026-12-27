package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "Preload Shot + Park", group = "Match")
public class PreloadShot extends AutoBase {
    private static final double START_X = 59.6, START_Y = 133.2, START_H = 270;
    private static final double PARK_CTRL_X = 53.4, PARK_CTRL_Y = 104;
    private static final double PARK_X = 9, PARK_Y = 111, PARK_H = 180;

    private static double rpm = RobotConfig.POLLEN_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;

    public PreloadShot() {
        super(VisionSubsystem.Alliance.RED);
    }

    @Override
    protected void addMenu() {
        menu.add("Alliance", () -> alliance.name(), this::toggleAlliance, this::toggleAlliance);
        addRpm("Shooter RPM", () -> rpm, v -> rpm = v);
        menu.number("Indexer speed", "%.0f%%", () -> indexerPercent, v -> indexerPercent = v, 5, 0, 100);
    }

    private void toggleAlliance() {
        alliance = alliance == VisionSubsystem.Alliance.RED
                ? VisionSubsystem.Alliance.BLUE : VisionSubsystem.Alliance.RED;
    }

    @Override
    protected Pose startPose() {
        return pose(START_X, START_Y, START_H);
    }

    @Override
    protected double indexerPercent() {
        return indexerPercent;
    }

    @Override
    protected void runRoutine() {
        step = "waiting for tag";
        runUntil(vision::hasTarget, RobotConfig.PRELOAD_TAG_TIMEOUT_S);
        shoot("preload", rpm, RobotConfig.AUTO_SHOT_GAP_S, RobotConfig.PRELOAD_FEED_S);
    }

    @Override
    protected String park() {
        Pose here = follower.pose();
        Pose park = facing(PARK_X, PARK_Y, PARK_H, here);
        return runPath(Paths.curve(here, pose(PARK_CTRL_X, PARK_CTRL_Y, PARK_H), park).linear(here, park),
                RobotConfig.AUTO_PARK_TIMEOUT_S);
    }
}
