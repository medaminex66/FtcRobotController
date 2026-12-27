package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

public class RevServoSubsystem extends TwoSpotServo {
    private final ElapsedTime moveTimer = new ElapsedTime();
    private final ElapsedTime closeTimer = new ElapsedTime();
    private boolean openForNectar = false;

    public RevServoSubsystem(HardwareMap hardwareMap) {
        super(hardwareMap, RobotConfig.REV_SERVO, "revservo.txt", RobotConfig.REV_SERVO_REVERSED,
                "SPOT 1", RobotConfig.REV_SERVO_POS_1, "SPOT 2", RobotConfig.REV_SERVO_POS_2);
        startAtSpot2(!RobotConfig.REV_SERVO_OPEN_IS_SPOT_2);
    }

    private void moveTo(boolean open) {
        if (open == RobotConfig.REV_SERVO_OPEN_IS_SPOT_2) toSpot2(); else toSpot1();
    }

    public void openForNectar() {
        closeTimer.reset();
        if (openForNectar) return;
        moveTo(true);
        openForNectar = true;
        moveTimer.reset();
    }

    public void update(boolean keepOpen) {
        if (!openForNectar) return;
        if (keepOpen) {
            closeTimer.reset();
        } else if (closeTimer.seconds() >= RobotConfig.REV_SERVO_NECTAR_OPEN_S) {
            moveTo(false);
            openForNectar = false;
        }
    }

    public boolean isReady() {
        return !openForNectar || !isConnected() || moveTimer.seconds() >= RobotConfig.REV_SERVO_MOVE_S;
    }

    @Override
    public void toggle() {
        openForNectar = false;
        super.toggle();
    }
}
