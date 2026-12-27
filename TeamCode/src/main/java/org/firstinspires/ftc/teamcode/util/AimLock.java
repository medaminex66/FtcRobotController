package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;

public class AimLock {
    private boolean locked = false;
    private boolean holding = false;
    private double targetHeadingRad = 0;
    private double errorDeg = 0;
    private double holdStartErrorDeg = 0;

    public double update(boolean wanted, TargetingSubsystem targeting, DriveSubsystem drive) {
        if (!wanted) {
            locked = false;
            holding = false;
            return 0;
        }
        double yawRad = drive.getYawRad();
        if (targeting.hasTarget()) {
            locked = true;
            holding = false;
            errorDeg = targeting.getAimErrorDeg();
            targetHeadingRad = yawRad - Math.toRadians(errorDeg);
            return targeting.getAimTurn();
        }
        if (!locked) return 0;
        if (!drive.isPinpointReady()) {
            locked = false;
            return 0;
        }

        double err = targetHeadingRad - yawRad;
        err = Math.atan2(Math.sin(err), Math.cos(err));
        errorDeg = -Math.toDegrees(err);
        if (!holding) {
            holding = true;
            holdStartErrorDeg = Math.abs(errorDeg);
        }
        if (Math.abs(errorDeg) > holdStartErrorDeg + RobotConfig.AIM_GIVE_UP_DEG) {
            locked = false;
            holding = false;
            return 0;
        }
        return TargetingSubsystem.turnFor(errorDeg);
    }

    public boolean isLocked() {
        return locked;
    }

    public double getErrorDeg() {
        return errorDeg;
    }
}
