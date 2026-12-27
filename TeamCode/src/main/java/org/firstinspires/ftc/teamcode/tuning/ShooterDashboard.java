package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;

final class ShooterDashboard {
    private static final int TRIM = 8;

    private ShooterDashboard() {
    }

    static void push(ShooterTune tune) {
        double[] v = valuesOf(tune);
        write(tune.piece, v);
        System.arraycopy(v, 0, synced(tune.piece), 0, v.length);
    }

    static boolean pull(ShooterTune tune) {
        double[] now = read(tune.piece);
        double[] before = synced(tune.piece);
        double[] v = valuesOf(tune);
        boolean edited = false;
        for (int i = 0; i < now.length; i++) {
            if (now[i] == before[i]) continue;
            edited = true;
            if (Double.isNaN(now[i]) || Double.isInfinite(now[i])) continue;
            v[i] = i == TRIM ? now[i] : Math.max(0, now[i]);
        }
        if (!edited) return false;
        tune.left.set(v[0], v[1], v[2], v[3]);
        tune.right.set(v[4], v[5], v[6], v[7]);
        tune.trim = v[TRIM];
        push(tune);
        tune.save();
        return true;
    }

    private static double[] valuesOf(ShooterTune tune) {
        return new double[]{
                tune.left.kP, tune.left.kI, tune.left.kD, tune.left.kF,
                tune.right.kP, tune.right.kI, tune.right.kD, tune.right.kF,
                tune.trim};
    }

    private static double[] synced(ShooterTune.Piece piece) {
        return piece == ShooterTune.Piece.NECTAR ? NectarDashboardConfig.SYNCED : PollenDashboardConfig.SYNCED;
    }

    private static double[] read(ShooterTune.Piece piece) {
        if (piece == ShooterTune.Piece.NECTAR) {
            return new double[]{
                    NectarDashboardConfig.leftP, NectarDashboardConfig.leftI,
                    NectarDashboardConfig.leftD, NectarDashboardConfig.leftF,
                    NectarDashboardConfig.rightP, NectarDashboardConfig.rightI,
                    NectarDashboardConfig.rightD, NectarDashboardConfig.rightF,
                    NectarDashboardConfig.trim};
        }
        return new double[]{
                PollenDashboardConfig.leftP, PollenDashboardConfig.leftI,
                PollenDashboardConfig.leftD, PollenDashboardConfig.leftF,
                PollenDashboardConfig.rightP, PollenDashboardConfig.rightI,
                PollenDashboardConfig.rightD, PollenDashboardConfig.rightF,
                PollenDashboardConfig.trim};
    }

    private static void write(ShooterTune.Piece piece, double[] v) {
        if (piece == ShooterTune.Piece.NECTAR) {
            NectarDashboardConfig.leftP = v[0];
            NectarDashboardConfig.leftI = v[1];
            NectarDashboardConfig.leftD = v[2];
            NectarDashboardConfig.leftF = v[3];
            NectarDashboardConfig.rightP = v[4];
            NectarDashboardConfig.rightI = v[5];
            NectarDashboardConfig.rightD = v[6];
            NectarDashboardConfig.rightF = v[7];
            NectarDashboardConfig.trim = v[8];
        } else {
            PollenDashboardConfig.leftP = v[0];
            PollenDashboardConfig.leftI = v[1];
            PollenDashboardConfig.leftD = v[2];
            PollenDashboardConfig.leftF = v[3];
            PollenDashboardConfig.rightP = v[4];
            PollenDashboardConfig.rightI = v[5];
            PollenDashboardConfig.rightD = v[6];
            PollenDashboardConfig.rightF = v[7];
            PollenDashboardConfig.trim = v[8];
        }
    }
}
