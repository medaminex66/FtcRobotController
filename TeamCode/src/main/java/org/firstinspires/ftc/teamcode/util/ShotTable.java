package org.firstinspires.ftc.teamcode.util;

public final class ShotTable {
    private ShotTable() {}

    public static double rpmFor(double distanceIn, double[] distances, double[] rpms) {
        int n = Math.min(distances.length, rpms.length);
        if (n == 0) return 0;
        if (distanceIn <= distances[0]) return rpms[0];
        if (distanceIn >= distances[n - 1]) return rpms[n - 1];

        for (int i = 0; i < n - 1; i++) {
            double d0 = distances[i], d1 = distances[i + 1];
            if (distanceIn <= d1) {
                double t = (distanceIn - d0) / (d1 - d0);
                return rpms[i] + t * (rpms[i + 1] - rpms[i]);
            }
        }
        return rpms[n - 1];
    }
}
