package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;

@Config("Shooter NECTAR")
public class NectarDashboardConfig {
    public static double leftP;
    public static double leftI;
    public static double leftD;
    public static double leftF;
    public static double rightP;
    public static double rightI;
    public static double rightD;
    public static double rightF;
    public static double trim;

    static final double[] SYNCED = new double[9];

    static {
        ShooterDashboard.push(ShooterTune.load(ShooterTune.Piece.NECTAR));
    }
}
