package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

public abstract class FlowerAuto extends AutoBase {
    private static final double START_X = 60.7, START_Y = 8;
    private static final double FRONT_X = 22.72;
    private static final double FLOWER_X = RobotConfig.WALL_GAP - 3;
    private static double flowerY = 46.4;
    private static final double P4_CTRL_X = 28.98, P4_CTRL_Y = 118.88;
    private static final double SHOOT_X = 66.15, SHOOT_Y = 133.43, SHOOT_H = -94;
    private static final double P5_CTRL_X = 18.07, P5_CTRL_Y = 116.86;
    private static final double P5_END_X = 19.22, P5_END_Y = 41.82;
    private static final double P6_END_X = RobotConfig.WALL_GAP, P6_END_Y = 19.9;
    private static final double GARDEN_X = RobotConfig.WALL_GAP, GARDEN_Y = RobotConfig.WALL_GAP - 3;
    private static final double P8_CTRL_X = 16.12, P8_CTRL_Y = 99.36;
    private static final double SHOOT2_X = 70.87, SHOOT2_Y = RobotConfig.FIELD_IN - RobotConfig.WALL_GAP, SHOOT2_H = -98;
    private static final double PARK_CTRL_X = 53.4, PARK_CTRL_Y = 104;
    private static final double PARK_X = RobotConfig.WALL_GAP, PARK_Y = 111;

    private static final double START_H = 90;
    private static final double INTAKE_H = 90;
    private static final double GARDEN_H = 190;
    private static final double PARK_H = 180;

    private static double rpm1 = RobotConfig.POLLEN_RPM;
    private static double rpm2 = RobotConfig.POLLEN_RPM;
    private static double rpm3 = RobotConfig.POLLEN_RPM;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static double feedS = RobotConfig.FLOWER_FEED_S;
    private static double parkAtS = RobotConfig.AUTO_PARK_AT_S;
    private static double gardenPercent = RobotConfig.AUTO_GARDEN_PERCENT;

    protected FlowerAuto(VisionSubsystem.Alliance alliance) {
        super(alliance);
    }

    @Override
    protected void addMenu() {
        menu.number("Flower Y (in)", "%.1f", () -> flowerY, v -> flowerY = v, 0.5, 0, RobotConfig.FIELD_IN);
        addRpm("RPM 1st shot (start)", () -> rpm1, v -> rpm1 = v);
        addRpm("RPM 2nd shot (after flower)", () -> rpm2, v -> rpm2 = v);
        addRpm("RPM 3rd shot (after garden)", () -> rpm3, v -> rpm3 = v);
        menu.number("Indexer speed", "%.0f%%", () -> indexerPercent, v -> indexerPercent = v, 5, 0, 100)
            .number("Max shoot time", "%.1f s", () -> feedS, v -> feedS = v, 0.5, 0.5, 6)
            .number("Garden drive speed", "%.0f%%", () -> gardenPercent, v -> gardenPercent = v, 5, 10, 100)
            .number("Park at (match clock)", "%.0f s", () -> parkAtS, v -> parkAtS = v, 1, 10, 30);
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
    protected double parkAtS() {
        return parkAtS;
    }

    @Override
    protected void setServosAtStart() {
        ramp.up();
        revServo.hold();
    }

    @Override
    protected void runRoutine() {
        alignAndShoot("1st", rpm1, false);

        step = "Path 1: to the front of the flower";
        Pose here = follower.pose();
        Pose front = pose(FRONT_X, flowerY, INTAKE_H);
        runPath(Paths.line(here, front).linear(here, front), RobotConfig.AUTO_LEG_TIMEOUT_S);
        step = "lining up in front of the flower";
        runFor(RobotConfig.FLOWER_LINE_UP_S);

        intake.in();
        step = "Path 2: straight into the flower (intake on)";
        Pose flower = pose(FLOWER_X, flowerY, INTAKE_H);
        runPath(Paths.line(front, flower).constant(front), RobotConfig.AUTO_LEG_TIMEOUT_S);
        step = "at the flower: intaking";
        runFor(RobotConfig.AUTO_INTAKE_WAIT_S);

        step = "Path 3: straight back out";
        here = follower.pose();
        Pose out = pose(here.x(), flowerY, INTAKE_H);
        runPath(Paths.line(out, front).constant(front), RobotConfig.AUTO_LEG_TIMEOUT_S);

        step = "Path 4: curve to the shoot spot";
        here = follower.pose();
        Pose shootSpot = pose(SHOOT_X, SHOOT_Y, SHOOT_H);
        runPath(Paths.curve(here, pose(P4_CTRL_X, P4_CTRL_Y, SHOOT_H), shootSpot)
                .linear(here, shootSpot), RobotConfig.AUTO_LONG_LEG_TIMEOUT_S);
        intake.stop();

        alignAndShoot("2nd", rpm2, true);

        step = "Path 5: curve down the left side";
        here = follower.pose();
        Pose p5End = facing(P5_END_X, P5_END_Y, GARDEN_H, here);
        runPath(Paths.curve(here, pose(P5_CTRL_X, P5_CTRL_Y, GARDEN_H), p5End)
                .linear(here, p5End), RobotConfig.AUTO_LONG_LEG_TIMEOUT_S);

        step = "Path 6: to the left wall";
        here = follower.pose();
        Pose p6End = facing(P6_END_X, P6_END_Y, GARDEN_H, here);
        runPath(Paths.line(here, p6End).linear(here, p6End), RobotConfig.AUTO_LEG_TIMEOUT_S);

        intake.in();
        step = String.format("Path 7: into the garden SLOW (%.0f%%), intake on", gardenPercent);
        here = follower.pose();
        Pose garden = facing(GARDEN_X, GARDEN_Y, GARDEN_H, here);
        runPath(Paths.line(here, garden).linear(here, garden)
                .with(Constants.foresightConfig.maxPathSpeed.at(gardenPercent / 100)), RobotConfig.AUTO_LEG_TIMEOUT_S / (gardenPercent / 100));
        step = "in the garden: intaking";
        runFor(RobotConfig.AUTO_INTAKE_WAIT_S);

        step = "Path 8: back to the shoot spot";
        here = follower.pose();
        Pose back = facing(SHOOT2_X, SHOOT2_Y, SHOOT2_H, here);
        runPath(Paths.curve(here, pose(P8_CTRL_X, P8_CTRL_Y, SHOOT2_H), back)
                .linear(here, back), RobotConfig.AUTO_LONG_LEG_TIMEOUT_S);
        intake.stop();

        alignAndShoot("3rd", rpm3, true);
    }

    private void alignAndShoot(String which, double rpm, boolean align) {
        if (align) {
            alignToTag(RobotConfig.FLOWER_ALIGN_TRIES, RobotConfig.FLOWER_TAG_WAIT_S);
            runFor(RobotConfig.AUTO_AFTER_ALIGN_S);
        }
        shoot(which, rpm, RobotConfig.AUTO_SHOT_GAP_S, feedS);
    }

    @Override
    protected String park() {
        Pose here = follower.pose();
        Pose parkSpot = facing(PARK_X, PARK_Y, PARK_H, here);
        return runPath(Paths.curve(here, pose(PARK_CTRL_X, PARK_CTRL_Y, PARK_H), parkSpot)
                .linear(here, parkSpot), RobotConfig.AUTO_PARK_TIMEOUT_S);
    }
}
