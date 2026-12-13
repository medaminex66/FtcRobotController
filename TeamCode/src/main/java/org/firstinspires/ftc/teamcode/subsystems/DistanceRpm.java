package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.util.ShotTable;

public final class DistanceRpm {
    private DistanceRpm() {}

    public static boolean ENABLED = true;

    public static double[] distances(boolean pollen) {
        return pollen ? RobotConfig.POLLEN_MAP_DIST_IN : RobotConfig.NECTAR_MAP_DIST_IN;
    }

    public static double[] rpms(boolean pollen) {
        return pollen ? RobotConfig.POLLEN_MAP_RPM : RobotConfig.NECTAR_MAP_RPM;
    }

    public static boolean hasMap(boolean pollen) {
        return Math.min(distances(pollen).length, rpms(pollen).length) > 0;
    }

    public static double rpmFor(double distanceIn, boolean pollen) {
        return ShotTable.rpmFor(distanceIn, distances(pollen), rpms(pollen));
    }

    public static double rpmFor(double distanceIn) {
        return rpmFor(distanceIn, false);
    }

    public static double rpmOr(TargetingSubsystem targeting, double fallbackRpm, boolean pollen) {
        if (!ENABLED || !targeting.hasDistance() || !hasMap(pollen)) return fallbackRpm;
        return rpmFor(targeting.getDistanceIn(), pollen);
    }

    public static double rpmOr(TargetingSubsystem targeting, double fallbackRpm) {
        return rpmOr(targeting, fallbackRpm, false);
    }
}
