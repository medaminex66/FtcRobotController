/*
package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class xlockSubsystem {
    private final DcMotor frWheel, flWheel, brWheel, blWheel;
    private final GoBildaPinpointDriver pinpoint;
    private double headingOffset = 0;
    private boolean fieldCentric = true;
    private double speedPercent = 100;
    private double turnPercent = 100;

    private boolean headingHold = true;
    private double holdHeading = 0;
    private final ElapsedTime settleTimer = new ElapsedTime();

    public xlockSubsystem(HardwareMap hardwareMap) {
        frWheel = hardwareMap.get(DcMotor.class, RobotConfig.FR_WHEEL);
        flWheel = hardwareMap.get(DcMotor.class, RobotConfig.FL_WHEEL);
        brWheel = hardwareMap.get(DcMotor.class, RobotConfig.BR_WHEEL);
        blWheel = hardwareMap.get(DcMotor.class, RobotConfig.BL_WHEEL);

        frWheel.setDirection(RobotConfig.FR_DIRECTION);
        flWheel.setDirection(RobotConfig.FL_DIRECTION);
        brWheel.setDirection(RobotConfig.BR_DIRECTION);
        blWheel.setDirection(RobotConfig.BL_DIRECTION);

        for (DcMotor m : new DcMotor[]{frWheel, flWheel, brWheel, blWheel}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

    }
    public class lockdrive(
            flWheel.setPower(0);

    )




    public void stop() {
        flWheel.setPower(0);
        frWheel.setPower(0);
        blWheel.setPower(0);
        brWheel.setPower(0);
    }

    public void setSpeed(double percent) {
        speedPercent = percent;
    }

    public void setTurnSpeed(double percent) {
        turnPercent = percent;
    }

    public double getSpeedPercent() {
        return speedPercent;
    }

    public double getTurnPercent() {
        return turnPercent;
    }

    private double scaled(double stick) {
        return shape(stick) * speedPercent / 100.0;
    }

    private static double shape(double stick) {
        return applyDeadzone(Math.pow(stick, 3));
    }

    private static double applyDeadzone(double v) {
        return (Math.abs(v) < RobotConfig.DEADZONE) ? 0.0 : v;
    }
}
*/