package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;

class ShotDropMeter {
    private final ShooterTune tune;
    private final ElapsedTime holdTimer = new ElapsedTime();
    private boolean measuring = false, wasFeeding = false, tooSmall = false;
    private double empty, smallest, drop, peakLeft, peakRight;
    private int shots;

    ShotDropMeter(ShooterTune tune) {
        this.tune = tune;
    }

    void start() {
        measuring = true;
        wasFeeding = tooSmall = false;
        empty = -1;
        smallest = Double.MAX_VALUE;
        shots = 0;
    }

    void clear() {
        measuring = false;
        tune.saveShotDrop(0);
    }

    boolean isMeasuring() {
        return measuring;
    }

    void update(ShooterSubsystem shooter, boolean feeding) {
        double left = Math.min(shooter.getLeftRpm(), shooter.getTargetRpm());
        double right = Math.min(shooter.getRightRpm(), shooter.getTargetRpm());
        if (feeding) {
            if (!wasFeeding) {
                holdTimer.reset();
                drop = 0;
                peakLeft = left;
                peakRight = right;
            }
            peakLeft = Math.max(peakLeft, left);
            peakRight = Math.max(peakRight, right);
            drop = Math.max(drop, Math.max(peakLeft - left, peakRight - right));
        } else if (wasFeeding) {
            finishHold();
        }
        wasFeeding = feeding;
    }

    private void finishHold() {
        if (empty < 0) {
            if (holdTimer.seconds() >= RobotConfig.SHOT_DROP_EMPTY_S) empty = drop;
            return;
        }
        tooSmall = drop < empty + RobotConfig.SHOT_DROP_MIN_GAP_RPM;
        if (tooSmall) return;
        smallest = Math.min(smallest, drop);
        if (++shots < RobotConfig.SHOT_DROP_SHOTS) return;
        measuring = false;
        tune.saveShotDrop((empty + smallest) / 2);
    }

    String status() {
        if (!measuring) return tune.shotDrop > 0 ? String.format("%.0f RPM", tune.shotDrop) : "not measured";
        if (empty < 0) return wasFeeding && holdTimer.seconds() >= RobotConfig.SHOT_DROP_EMPTY_S
                ? "let go of RB" : "EMPTY, hold RB 2 s";
        if (tooSmall) return String.format("only %.0f, empty was %.0f, shoot again", drop, empty);
        return String.format("load 1, hold RB, let go after the shot (%d/%d)", shots, RobotConfig.SHOT_DROP_SHOTS);
    }
}
