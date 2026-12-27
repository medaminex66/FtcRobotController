package org.firstinspires.ftc.teamcode.Paths;

import com.pedropathing.api.Paths;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

public abstract class NewOptimized2TipPath extends AutoBase {
    private static final double START_X = 56, START_Y = 8, START_H = 90;
    private static final double V2_START_X = 58.5, V2_START_Y = 8.68;
    private static final double GARDEN_X = RobotConfig.WALL_GAP - 3, GARDEN_Y = RobotConfig.WALL_GAP - 3, GARDEN_H = 120;
    private static final double V2_WALL_X = 0, V2_WALL_Y = 35.37;
    private static final double V2_WALL_PRESS_IN = 0.5, V2_GARDEN_Y = 6.8, V2_H = 180;
    private static final double V2_CHECK_X = 16, V2_CHECK_Y = 16;
    private static final double V2_UP_C1_X = 4, V2_UP_C1_Y = 35;
    private static final double V2_UP_C2_X = 18, V2_UP_C2_Y = 115;
    private static final double V2_SHOOT_X = 55.6, V2_SHOOT_Y = 132.93;
    private static final double V2_SHOOT2_X = 55.54, V2_SHOOT2_Y = 132.87;
    private static final double V2_C1_X = 19.49, V2_C1_Y = 60.67;
    private static final double P2_C1_X = 40.33, P2_C1_Y = 56.79;
    private static final double P2_C2_X = 13.02, P2_C2_Y = 122.46;
    private static final double SHOOT_X = 65.78, SHOOT_Y = 130.99, SHOOT_H = -99;
    private static final double P3_X = 46.22, P3_Y = 118.43;
    private static final double V2_P3_X = 43.37, V2_P3_Y = 113.72;
    private static final double V2_P4_X = 42.88, V2_P4_Y = 135.06;
    private static final double V2_P5_X = 43.44, V2_P5_Y = 112.15;
    private static final double P4_X = 46.30, P4_Y = 137.40;
    private static final double P5_X = 46.39, P5_Y = 108.79;
    private static final double PICKUP_H = 0;
    private static final double SHOOT2_X = 64.80, SHOOT2_Y = 130.69, SHOOT2_H = -109;
    private static final double PARK_X = RobotConfig.WALL_GAP, PARK_Y = 99.06, PARK_H = 0;
    private static final double V2_PARK_X = 16.8, V2_PARK_Y = 118.13;

    private static double rpm1 = RobotConfig.POLLEN_RPM;
    private static double rpm2 = RobotConfig.POLLEN_RPM + RobotConfig.TWO_TIP_TOP_SPOT_RPM_BOOST;
    private static double rpm3 = RobotConfig.POLLEN_RPM + RobotConfig.TWO_TIP_TOP_SPOT_RPM_BOOST;
    private static double indexerPercent = RobotConfig.POLLEN_INDEXER_PERCENT;
    private static double feedS = RobotConfig.TWO_TIP_FEED_S;
    private static double alignTries = RobotConfig.TWO_TIP_ALIGN_TRIES;
    private static double parkAtS = RobotConfig.TWO_TIP_PARK_AT_S;
    private static double gardenPercent = RobotConfig.AUTO_GARDEN_PERCENT;

    private final boolean v2;
    private final ElapsedTime rampTimer = new ElapsedTime();
    private boolean rampUp = false;

    protected NewOptimized2TipPath(VisionSubsystem.Alliance alliance) {
        this(alliance, false);
    }

    protected NewOptimized2TipPath(VisionSubsystem.Alliance alliance, boolean v2) {
        super(alliance);
        this.v2 = v2;
    }

    private String pathName(int v1Number) {
        return "Path " + (v2 ? v1Number + 1 : v1Number);
    }

    @Override
    protected void addMenu() {
        addRpm("RPM 1st shot (start)", () -> rpm1, v -> rpm1 = v);
        addRpm("RPM 2nd shot (after garden)", () -> rpm2, v -> rpm2 = v);
        addRpm("RPM 3rd shot (after top pickup)", () -> rpm3, v -> rpm3 = v);
        menu.number("Indexer speed", "%.0f%%", () -> indexerPercent, v -> indexerPercent = v, 5, 0, 100)
            .number("Max shoot time", "%.1f s", () -> feedS, v -> feedS = v, 0.5, 0.5, 6)
            .number("Garden drive speed", "%.0f%%", () -> gardenPercent, v -> gardenPercent = v, 5, 10, 100)
            .number("Align tries", "%.0f", () -> alignTries, v -> alignTries = v, 1, 1, 3)
            .number("Park at (match clock)", "%.0f s", () -> parkAtS, v -> parkAtS = v, 1, 10, 30);
    }

    @Override
    protected Pose startPose() {
        return v2 ? pose(V2_START_X, V2_START_Y, START_H) : pose(START_X, START_Y, START_H);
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
    protected void runRoutine() {
        alignAndShoot("1st", rpm1, false);

        Pose here;
        if (v2) {
            step = "Path 1: to the left wall";
            here = follower.pose();
            Pose wall = facing(V2_WALL_X, V2_WALL_Y, V2_H, here);
            runPath(Paths.line(here, wall).linear(here, wall), RobotConfig.AUTO_LEG_TIMEOUT_S, null, wall);
            intake.in();
            step = String.format("Path 2: down into the garden SLOW (%.0f%%), intake on", gardenPercent);
            here = follower.pose();
            Pose garden = facing(here.x() - V2_WALL_PRESS_IN, V2_GARDEN_Y, V2_H, wall);
            runPath(Paths.line(here, garden).constant(garden)
                    .with(Constants.foresightConfig.maxPathSpeed.at(gardenPercent / 100)), RobotConfig.AUTO_LEG_TIMEOUT_S);
        } else {
            intake.in();
            step = String.format("Path 1: into the garden SLOW (%.0f%%), intake on", gardenPercent);
            here = follower.pose();
            Pose garden = facing(GARDEN_X, GARDEN_Y, GARDEN_H, here);
            runPath(Paths.line(here, garden).linear(here, garden)
                    .with(Constants.foresightConfig.maxPathSpeed.at(gardenPercent / 100)), RobotConfig.AUTO_LONG_LEG_TIMEOUT_S / (gardenPercent / 100));
        }
        step = "in the garden: intaking";
        runFor(RobotConfig.AUTO_INTAKE_WAIT_S);

        if (v2 && seesHiveTag()) {
            step = "tag seen, hive not tipped: back to the start spot";
            here = follower.pose();
            Pose start = facing(V2_START_X, V2_START_Y, START_H, here);
            runPath(Paths.line(here, start).linear(here, start), RobotConfig.AUTO_LEG_TIMEOUT_S);
            intake.stop();

            alignAndShoot("2nd (start spot)", rpm1, true);

            step = "curve up to the top-wall pickup";
            here = follower.pose();
            Pose below = facing(V2_P3_X, V2_P3_Y, PICKUP_H, here);
            curveWithRamp(Paths.curve(here, pose(V2_UP_C1_X, V2_UP_C1_Y, PICKUP_H), pose(V2_UP_C2_X, V2_UP_C2_Y, PICKUP_H),
                    below).linear(here, below));
        } else {
            step = pathName(2) + ": curve to the shooting spot";
            here = follower.pose();
            Pose shootSpot = facing(v2 ? V2_SHOOT_X : SHOOT_X, v2 ? V2_SHOOT_Y : SHOOT_Y, SHOOT_H, here);
            ramp.up();
            rampUp = true;
            runPath(Paths.curve(here, v2 ? pose(V2_C1_X, V2_C1_Y, SHOOT_H) : pose(P2_C1_X, P2_C1_Y, SHOOT_H),
                    pose(P2_C2_X, P2_C2_Y, SHOOT_H), shootSpot).linear(here, shootSpot), RobotConfig.AUTO_LONG_LEG_TIMEOUT_S);
            rampUp = false;
            ramp.pushDown();
            rampTimer.reset();
            intake.stop();

            alignAndShoot("2nd", rpm2, true);

            step = pathName(3) + ": below the top-wall pickup";
            here = follower.pose();
            Pose p3 = facing(v2 ? V2_P3_X : P3_X, v2 ? V2_P3_Y : P3_Y, PICKUP_H, here);
            runPath(Paths.line(here, p3).linear(here, p3), RobotConfig.AUTO_LEG_TIMEOUT_S);
        }

        intake.in();
        step = pathName(4) + ": straight up into the pickup (intake on)";
        here = follower.pose();
        Pose p4 = v2 ? pose(V2_P4_X, V2_P4_Y, PICKUP_H) : pose(P4_X, P4_Y, PICKUP_H);
        runPath(Paths.line(here, p4).constant(p4), RobotConfig.AUTO_LEG_TIMEOUT_S, null, p4);
        step = "at the top-wall pickup: intaking";
        runFor(RobotConfig.AUTO_INTAKE_WAIT_S);

        step = pathName(5) + ": straight back down";
        here = follower.pose();
        Pose p5 = v2 ? pose(V2_P5_X, V2_P5_Y, PICKUP_H) : pose(P5_X, P5_Y, PICKUP_H);
        runPath(Paths.line(here, p5).constant(p5), RobotConfig.AUTO_LEG_TIMEOUT_S);

        step = pathName(6) + ": to the shooting spot";
        here = follower.pose();
        Pose shoot2 = facing(v2 ? V2_SHOOT2_X : SHOOT2_X, v2 ? V2_SHOOT2_Y : SHOOT2_Y, SHOOT2_H, here);
        runPath(Paths.line(here, shoot2).linear(here, shoot2), RobotConfig.AUTO_LEG_TIMEOUT_S);
        intake.stop();

        alignAndShoot("3rd", rpm3, true);
    }

    private boolean seesHiveTag() {
        step = "hive check: backing out of the garden";
        Pose here = follower.pose();
        Pose spot = new Pose(V2_CHECK_X, V2_CHECK_Y, here.heading());
        runPath(Paths.line(here, spot).constant(spot), RobotConfig.AUTO_LEG_TIMEOUT_S);

        step = "hive check: turning to the hive";
        here = follower.pose();
        double hiveDeg = Math.toDegrees(Math.atan2(RobotConfig.HIVE_Y - here.y(), RobotConfig.HIVE_X - here.x()));
        turnTo(facing(here.x(), here.y(), hiveDeg, here), RobotConfig.HIVE_TURN_TIMEOUT_S);

        step = "hive check: looking for the tag";
        runUntil(targeting::hasTarget, RobotConfig.HIVE_LOOK_S);
        return targeting.hasTarget();
    }

    private void curveWithRamp(Path path) {
        ramp.pushDown();
        rampTimer.reset();
        runPath(path, RobotConfig.AUTO_LONG_LEG_TIMEOUT_S);
    }

    @Override
    protected void setServosAtStart() {
        super.setServosAtStart();
        ramp.pushDown();
        rampTimer.reset();
    }

    @Override
    protected void everyLoop() {
        if (rampUp || rampTimer.seconds() < RobotConfig.RAMP_PUSH_S) return;
        ramp.pushDown();
        rampTimer.reset();
    }

    private void alignAndShoot(String which, double rpm, boolean align) {
        if (align) {
            alignToTag((int) alignTries, RobotConfig.TWO_TIP_TAG_WAIT_S);
            runFor(RobotConfig.AUTO_AFTER_ALIGN_S);
        }
        shoot(which, rpm, RobotConfig.AUTO_SHOT_GAP_S, feedS);
    }

    @Override
    protected String park() {
        step = pathName(7) + ": parking";
        Pose here = follower.pose();
        Pose parkSpot = facing(v2 ? V2_PARK_X : PARK_X, v2 ? V2_PARK_Y : PARK_Y, PARK_H, here);
        return runPath(Paths.line(here, parkSpot).linear(here, parkSpot), RobotConfig.AUTO_PARK_TIMEOUT_S);
    }
}
