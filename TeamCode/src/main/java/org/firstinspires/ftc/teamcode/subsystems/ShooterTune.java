package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.Locale;

public class ShooterTune {
    public enum Piece {
        NECTAR("nectar_tune_v2.txt", "nectar_shot_drop.txt"), POLLEN("pollen_tune_v2.txt", "pollen_shot_drop.txt");

        private final String fileName, dropFileName;

        Piece(String fileName, String dropFileName) {
            this.fileName = fileName;
            this.dropFileName = dropFileName;
        }

        public double rpm() {
            return this == NECTAR ? RobotConfig.NECTAR_RPM : RobotConfig.POLLEN_RPM;
        }

        public double indexerPercent() {
            return this == NECTAR ? RobotConfig.NECTAR_INDEXER_PERCENT : RobotConfig.POLLEN_INDEXER_PERCENT;
        }

        private double shotDrop() {
            return this == NECTAR ? RobotConfig.NECTAR_SHOT_DROP_RPM : RobotConfig.POLLEN_SHOT_DROP_RPM;
        }

        private double[] leftPidf() {
            return this == NECTAR ? RobotConfig.NECTAR_LEFT_PIDF : RobotConfig.POLLEN_LEFT_PIDF;
        }

        private double[] rightPidf() {
            return this == NECTAR ? RobotConfig.NECTAR_RIGHT_PIDF : RobotConfig.POLLEN_RIGHT_PIDF;
        }
    }

    public final Piece piece;
    public final ShooterSubsystem.Gains gains;
    public final ShooterSubsystem.Pidf left, right;
    public double trim = 0;
    public double shotDrop;

    private ShooterTune(Piece piece) {
        this.piece = piece;
        gains = new ShooterSubsystem.Gains(piece.leftPidf(), piece.rightPidf());
        left = gains.left;
        right = gains.right;
        shotDrop = loadShotDrop(piece);
    }

    private static File file(Piece piece) {
        return AppUtil.getInstance().getSettingsFile(piece.fileName);
    }

    public static ShooterTune load(Piece piece) {
        ShooterTune t = new ShooterTune(piece);
        File f = file(piece);
        if (!f.exists()) return t;
        try {
            String[] parts = ReadWriteFile.readFile(f).trim().split(",");
            double[] v = new double[9];
            for (int i = 0; i < v.length; i++) v[i] = Double.parseDouble(parts[i].trim());
            t.left.set(v[0], v[1], v[2], v[3]);
            t.right.set(v[4], v[5], v[6], v[7]);
            t.trim = v[8];
            return t;
        } catch (Exception e) {
            return new ShooterTune(piece);
        }
    }

    private static File dropFile(Piece piece) {
        return AppUtil.getInstance().getSettingsFile(piece.dropFileName);
    }

    private static double loadShotDrop(Piece piece) {
        File f = dropFile(piece);
        if (!f.exists()) return piece.shotDrop();
        try {
            return Double.parseDouble(ReadWriteFile.readFile(f).trim());
        } catch (Exception e) {
            return piece.shotDrop();
        }
    }

    public void saveShotDrop(double rpm) {
        shotDrop = rpm;
        ReadWriteFile.writeFile(dropFile(piece), String.format(Locale.US, "%.0f", rpm));
    }

    public double rpm() {
        return piece.rpm() + trim;
    }

    public void save() {
        ReadWriteFile.writeFile(file(piece), String.format(Locale.US,
                "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.0f",
                left.kP, left.kI, left.kD, left.kF, right.kP, right.kI, right.kD, right.kF, trim));
    }

    public void resetToCode() {
        File f = file(piece);
        if (f.exists()) f.delete();
        left.set(piece.leftPidf());
        right.set(piece.rightPidf());
        trim = 0;
    }
}
