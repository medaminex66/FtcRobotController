package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

public class ShooterTune {
    public enum Piece { NECTAR, POLLEN }

    public final Piece piece;
    public double kP, kI, kD, kF, trim;
    private boolean fromFile = false;
    private final ShooterSubsystem.Gains gains = new ShooterSubsystem.Gains();

    private ShooterTune(Piece piece) {
        this.piece = piece;
        setToCodeValues();
    }

    private static File file(Piece piece) {
        return AppUtil.getInstance().getSettingsFile(piece == Piece.NECTAR ? "nectar_tune.txt" : "pollen_tune.txt");
    }

    public static ShooterTune load(Piece piece) {
        ShooterTune t = new ShooterTune(piece);
        try {
            File f = file(piece);
            if (f.exists()) {
                String[] p = ReadWriteFile.readFile(f).trim().split(",");
                t.kP = Double.parseDouble(p[0]);
                t.kI = Double.parseDouble(p[1]);
                t.kD = Double.parseDouble(p[2]);
                t.kF = Double.parseDouble(p[3]);
                t.trim = Double.parseDouble(p[4]);
                t.fromFile = true;
            }
        } catch (Exception e) {
            t.setToCodeValues();
        }
        return t;
    }

    public void save() {
        ReadWriteFile.writeFile(file(piece),
                String.format(Locale.US, "%.6f,%.6f,%.6f,%.4f,%.0f", kP, kI, kD, kF, trim));
        fromFile = true;
    }

    public void resetToCode() {
        File f = file(piece);
        if (f.exists()) f.delete();
        setToCodeValues();
        fromFile = false;
    }

    private void setToCodeValues() {
        if (piece == Piece.NECTAR) {
            kP = RobotConfig.SHOOTER_KP;
            kI = RobotConfig.SHOOTER_KI;
            kD = RobotConfig.SHOOTER_KD;
            kF = 1.0;
        } else {
            kP = RobotConfig.POLLEN_SHOOTER_KP;
            kI = RobotConfig.POLLEN_SHOOTER_KI;
            kD = RobotConfig.POLLEN_SHOOTER_KD;
            kF = RobotConfig.POLLEN_SHOOTER_KF;
        }
        trim = 0;
    }

    public ShooterSubsystem.Gains gains() {
        gains.kP = kP;
        gains.kI = kI;
        gains.kD = kD;
        gains.kF = kF;
        return gains;
    }

    public void copyInto(ShooterSubsystem.Gains g) {
        g.kP = kP;
        g.kI = kI;
        g.kD = kD;
        g.kF = kF;
    }

    public boolean isFromFile() {
        return fromFile;
    }

    public String source() {
        return fromFile ? "saved by Tune " + piece : "RobotConfig (nothing saved)";
    }

    public String summary() {
        return String.format(Locale.US, "P %.4f  I %.4f  D %.4f  F %.2f  trim %+.0f", kP, kI, kD, kF, trim);
    }
}
