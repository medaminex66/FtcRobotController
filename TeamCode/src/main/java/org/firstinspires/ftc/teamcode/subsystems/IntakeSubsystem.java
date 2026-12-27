package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

public class IntakeSubsystem {
    private final DcMotor motor;
    private double speedPercent = 100;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, RobotConfig.INTAKE);
        motor.setDirection(RobotConfig.INTAKE_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void in() {
        motor.setPower(RobotConfig.INTAKE_POWER * speedPercent / 100.0);
    }

    public void reverse() {
        motor.setPower(RobotConfig.INTAKE_REVERSE_POWER * speedPercent / 100.0);
    }

    public void stop() {
        motor.setPower(0);
    }

    public void setSpeed(double percent) {
        speedPercent = Range.clip(percent, 0, 100);
    }

    public double getSpeedPercent() {
        return speedPercent;
    }
}
