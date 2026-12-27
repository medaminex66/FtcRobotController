package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;

public class RampSubsystem extends TwoSpotServo {
    public RampSubsystem(HardwareMap hardwareMap) {
        super(hardwareMap, RobotConfig.RAMP, "ramp.txt", RobotConfig.RAMP_REVERSED,
                "DOWN", RobotConfig.RAMP_DOWN_POS, "UP", RobotConfig.RAMP_UP_POS);
    }

    public void down() {
        toSpot1();
    }

    private boolean nudged = false;

    public void pushDown() {
        down();
        hold();
        nudged = !nudged;
        if (nudged) setPosition(Math.min(1, getPos1() + RobotConfig.RAMP_NUDGE));
    }

    public void up() {
        toSpot2();
    }
}
