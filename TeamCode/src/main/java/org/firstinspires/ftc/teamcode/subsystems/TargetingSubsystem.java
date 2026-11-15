package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class TargetingSubsystem {
    private final VisionSubsystem vision;
    private final ElapsedTime dtTimer = new ElapsedTime();

    private boolean hasTarget = false;
    private boolean hasDistance = false;
    private double aimErrorDeg = 0;
    private double lastErrorDeg = 0;
    private double errorRateDegPerSec = 0;
    private double distanceIn = 0;

    public TargetingSubsystem(VisionSubsystem vision) {
        this.vision = vision;
    }

    public void update() {
        double dt = dtTimer.seconds();
        dtTimer.reset();

        boolean hadTarget = hasTarget;
        hasTarget = vision.hasTarget();
        if (!hasTarget) {
            errorRateDegPerSec = 0;
            return;
        }

        aimErrorDeg = vision.getTxDeg() - RobotConfig.AIM_OFFSET_DEG;

        if (hadTarget && dt > 0) {
            double rawRate = (aimErrorDeg - lastErrorDeg) / dt;
            errorRateDegPerSec += 0.3 * (rawRate - errorRateDegPerSec);
        } else {
            errorRateDegPerSec = 0;
        }
        lastErrorDeg = aimErrorDeg;

        double d = vision.getDistanceIn();
        if (!hasDistance) {
            distanceIn = d;
            hasDistance = true;
        } else {
            distanceIn += RobotConfig.DISTANCE_FILTER * (d - distanceIn);
        }
    }

    public boolean hasTarget() {
        return hasTarget;
    }

    public boolean hasDistance() {
        return hasDistance;
    }

    public double getDistanceIn() {
        return distanceIn;
    }

    public double getAimErrorDeg() {
        return aimErrorDeg;
    }

    public boolean isAimed() {
        return hasTarget && Math.abs(aimErrorDeg) < RobotConfig.AIM_TOLERANCE_DEG;
    }

    public double getAimTurn() {
        if (!hasTarget) return 0;

        double u = RobotConfig.AIM_KP * aimErrorDeg + RobotConfig.AIM_KD * errorRateDegPerSec;
        if (Math.abs(aimErrorDeg) > RobotConfig.AIM_TOLERANCE_DEG) {
            u += Math.signum(aimErrorDeg) * RobotConfig.AIM_KS;
        } else {
            u = 0;
        }
        u = Range.clip(u, -RobotConfig.AIM_MAX_TURN, RobotConfig.AIM_MAX_TURN);
        return u * RobotConfig.AIM_TURN_DIRECTION;
    }

    public static double turnFor(double errorDeg) {
        if (Math.abs(errorDeg) < RobotConfig.AIM_TOLERANCE_DEG) return 0;
        double u = RobotConfig.AIM_KP * errorDeg + Math.signum(errorDeg) * RobotConfig.AIM_KS;
        u = Range.clip(u, -RobotConfig.AIM_MAX_TURN, RobotConfig.AIM_MAX_TURN);
        return u * RobotConfig.AIM_TURN_DIRECTION;
    }
}
