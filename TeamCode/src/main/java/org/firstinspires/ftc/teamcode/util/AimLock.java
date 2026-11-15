package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;

public class AimLock {
    private static final double GIVE_UP_EXTRA_DEG = 15;

    private boolean locked = false;
    private boolean holding = false;
    private boolean gaveUp = false;
    private double targetHeadingRad = 0;
    private double errorDeg = 0;
    private double holdStartErrorDeg = 0;

    public double update(boolean wanted, boolean tagVisible, double tagErrorDeg, double visibleTurn,
                         double yawRad, boolean pinpointReady) {
        if (!wanted) {
            locked = false;
            holding = false;
            gaveUp = false;
            return 0;
        }
        if (tagVisible) {
            locked = true;
            holding = false;
            gaveUp = false;
            targetHeadingRad = yawRad - Math.toRadians(tagErrorDeg);
            errorDeg = tagErrorDeg;
            return visibleTurn;
        }
        if (!locked) return 0;
        if (!pinpointReady) {
            locked = false;
            gaveUp = true;
            return 0;
        }

        double err = targetHeadingRad - yawRad;
        err = Math.atan2(Math.sin(err), Math.cos(err));
        errorDeg = -Math.toDegrees(err);
        if (!holding) {
            holding = true;
            holdStartErrorDeg = Math.abs(errorDeg);
        }
        if (Math.abs(errorDeg) > holdStartErrorDeg + GIVE_UP_EXTRA_DEG) {
            locked = false;
            holding = false;
            gaveUp = true;
            return 0;
        }
        return TargetingSubsystem.turnFor(errorDeg);
    }

    public boolean isLocked() {
        return locked;
    }

    public boolean isHolding() {
        return holding;
    }

    public boolean gaveUp() {
        return gaveUp;
    }

    public double getErrorDeg() {
        return errorDeg;
    }
}
