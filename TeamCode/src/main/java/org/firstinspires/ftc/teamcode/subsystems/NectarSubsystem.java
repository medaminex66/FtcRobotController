package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

public class NectarSubsystem {
    private static class Nectar {
        double arrivesAt;
        boolean seenByUp;
    }

    private final IndexerColorSubsystem low, up;
    private final List<Nectar> inside = new ArrayList<>();
    private final ElapsedTime seenTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private boolean next = false;
    private int shots = 0;

    private double lowTicks = RobotConfig.NECTAR_PATH_TICKS[0], upTicks = RobotConfig.NECTAR_PATH_TICKS[1],
            pieceTicks = RobotConfig.NECTAR_PATH_TICKS[2];
    private boolean measuring = false;
    private double lowAt, upAt, firstShotAt;
    private double lowSeenAt, upSeenAt;

    public NectarSubsystem(HardwareMap hardwareMap) {
        low = new IndexerColorSubsystem(hardwareMap, RobotConfig.INDEXER_COLOR);
        up = IndexerColorSubsystem.tryCreate(hardwareMap, RobotConfig.UP_COLOR);
        load();
    }

    public boolean update(ShooterSubsystem shooter, double travel, boolean feeding) {
        boolean lowArrived = low.update();
        boolean upArrived = up != null && up.update();
        if (feeding) feedTimer.reset();
        boolean shot = shooter.getShots() != shots && feedTimer.seconds() < RobotConfig.COLOR_SHOT_WINDOW_S;
        shots = shooter.getShots();
        if (measuring) measure(lowArrived, upArrived, shot, travel);

        if (shot && next && !isMeasured()) inside.remove(0);
        if (lowArrived || isAnother(low, lowSeenAt, travel)) {
            track(false, travel);
            lowSeenAt = travel;
        }
        if (upArrived || isAnother(up, upSeenAt, travel)) {
            track(true, travel);
            upSeenAt = travel;
        }
        if (low.seesColor() || (up != null && up.seesColor())) seenTimer.reset();
        if (isMeasured()) {
            double margin = RobotConfig.NECTAR_MARGIN_PIECES * pieceTicks;
            double longest = Math.max(lowTicks, upTicks);
            inside.removeIf(n -> travel > n.arrivesAt + margin || travel < n.arrivesAt - longest - margin);
        }
        if (seenTimer.seconds() > RobotConfig.COLOR_NECTAR_MAX_S) inside.clear();

        double pieces = next ? RobotConfig.NECTAR_STAY_PIECES : RobotConfig.NECTAR_SWITCH_PIECES;
        next = !inside.isEmpty()
                && (!isMeasured() || inside.get(0).arrivesAt - travel < pieces * pieceTicks);
        return lowArrived || upArrived;
    }

    private boolean isAnother(IndexerColorSubsystem sensor, double seenAt, double travel) {
        return sensor != null && isMeasured() && sensor.seesColorNow() && travel - seenAt >= pieceTicks;
    }

    private void track(boolean isUp, double travel) {
        double ticks = isUp ? upTicks : lowTicks;
        if (isMeasured() && ticks <= 0) return;
        Nectar piece = null;
        for (Nectar n : inside) {
            boolean same = isMeasured()
                    ? Math.abs(n.arrivesAt - travel - ticks) < RobotConfig.NECTAR_MARGIN_PIECES * pieceTicks
                    : seenTimer.seconds() < RobotConfig.COLOR_SAME_PIECE_S;
            if (same || (isUp && !n.seenByUp)) {
                piece = n;
                break;
            }
        }
        if (piece == null) {
            if (inside.size() >= RobotConfig.COLOR_MAX_PIECES) return;
            piece = new Nectar();
            inside.add(piece);
        }
        piece.arrivesAt = travel + ticks;
        piece.seenByUp |= isUp;
    }

    public void forget() {
        inside.clear();
        next = false;
    }

    public boolean isInside() {
        return !inside.isEmpty();
    }

    public boolean isNext() {
        return next;
    }

    public void startMeasuring() {
        measuring = true;
        lowAt = upAt = firstShotAt = Double.NaN;
    }

    public void stopMeasuring() {
        measuring = false;
    }

    public boolean isMeasuring() {
        return measuring;
    }

    private void measure(boolean lowArrived, boolean upArrived, boolean shot, double travel) {
        if (lowArrived && Double.isNaN(lowAt)) lowAt = travel;
        if (upArrived && Double.isNaN(upAt)) upAt = travel;
        if (!shot || (Double.isNaN(lowAt) && Double.isNaN(upAt))) return;
        if (Double.isNaN(firstShotAt)) {
            firstShotAt = travel;
            return;
        }
        lowTicks = Double.isNaN(lowAt) ? 0 : firstShotAt - lowAt;
        upTicks = Double.isNaN(upAt) ? 0 : firstShotAt - upAt;
        pieceTicks = travel - firstShotAt;
        measuring = false;
        inside.clear();
        next = false;
        ReadWriteFile.writeFile(file(), String.format(Locale.US, "%.0f,%.0f,%.0f", lowTicks, upTicks, pieceTicks));
    }

    private boolean isMeasured() {
        return pieceTicks > 0;
    }

    public String measureStatus() {
        if (measuring) {
            return Double.isNaN(lowAt) && Double.isNaN(upAt) ? "put 2 NECTARs in, then shoot both"
                    : Double.isNaN(firstShotAt) ? "seen, shoot both" : "1 shot, 1 to go";
        }
        return isMeasured() ? String.format("%.0f / %.0f / %.0f", lowTicks, upTicks, pieceTicks) : "not measured";
    }

    private static File file() {
        return AppUtil.getInstance().getSettingsFile("nectar_path_v2.txt");
    }

    private void load() {
        if (!file().exists()) return;
        try {
            String[] v = ReadWriteFile.readFile(file()).trim().split(",");
            lowTicks = Double.parseDouble(v[0]);
            upTicks = Double.parseDouble(v[1]);
            pieceTicks = Double.parseDouble(v[2]);
        } catch (Exception e) {
            pieceTicks = 0;
        }
    }
}
