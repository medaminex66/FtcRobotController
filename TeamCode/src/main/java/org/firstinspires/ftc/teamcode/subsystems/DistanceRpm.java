package org.firstinspires.ftc.teamcode.subsystems;

import org.firstinspires.ftc.teamcode.util.ShotTable;

public final class DistanceRpm {
    private DistanceRpm() {}

    public static final boolean ENABLED = false;

    public static double tableRpm(double distanceIn) {
        return ShotTable.rpmFor(distanceIn, RobotConfig.SHOT_DISTANCES_IN, RobotConfig.SHOT_RPMS);
    }

    public static double rpmOr(TargetingSubsystem targeting, double fallbackRpm) {
        if (!ENABLED || !targeting.hasDistance()) return fallbackRpm;
        return tableRpm(targeting.getDistanceIn());
    }
}
