package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public class DriveSubsystem {
    private final DcMotor frWheel, flWheel, brWheel, blWheel;
    private final GoBildaPinpointDriver pinpoint;
    private double heading;
    private double headingOffset = 0;
    private boolean fieldCentric = true; // field-centric by default
    private double speedPercent = 100;
    private double turnPercent = 100;

    // Heading hold: while driving without turning, the Pinpoint keeps the robot pointed straight.
    private boolean headingHold = true;
    private boolean holding = false;
    private double holdHeading = 0;
    private double holdCorrection = 0;
    private final ElapsedTime settleTimer = new ElapsedTime();

    public DriveSubsystem(HardwareMap hardwareMap) {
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

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, RobotConfig.PINPOINT);
        pinpoint.resetPosAndIMU();
    }

    public void setFieldCentric(boolean fieldCentric) {
        this.fieldCentric = fieldCentric;
    }

    public boolean isFieldCentric() {
        return fieldCentric;
    }

    public void drive(double stickX, double stickY, double stickTurn) {
        double rx = applyDeadzone(Math.pow(stickTurn, 3)) * RobotConfig.TURN_SCALE * turnPercent / 100.0;
        double x = scaled(-stickX), y = scaled(stickY);
        double yaw = rawYaw();

        boolean translating = x != 0 || y != 0;
        if (!headingHold || rx != 0 || !translating) {
            // Driver is turning, or standing still: follow the robot's real heading.
            settleTimer.reset();
            holding = false;
            holdHeading = yaw;
            holdCorrection = 0;
        } else if (settleTimer.seconds() < RobotConfig.HEADING_HOLD_SETTLE_S) {
            // Just let go of the turn stick: let the robot stop rotating before locking on.
            holding = false;
            holdHeading = yaw;
            holdCorrection = 0;
        } else {
            holding = true;
            double error = Math.atan2(Math.sin(holdHeading - yaw), Math.cos(holdHeading - yaw));
            holdCorrection = Range.clip(RobotConfig.HEADING_HOLD_KP * error,
                    -RobotConfig.HEADING_HOLD_MAX, RobotConfig.HEADING_HOLD_MAX)
                    * RobotConfig.HEADING_HOLD_DIRECTION;
            rx = holdCorrection;
        }
        applyPowers(x, y, rx, yaw);
    }

    public void driveWithTurn(double stickX, double stickY, double turnPower) {
        // Something else (auto-aim) is steering: drop the hold so it re-locks afterwards.
        settleTimer.reset();
        holding = false;
        double yaw = rawYaw();
        holdHeading = yaw;
        applyPowers(scaled(-stickX), scaled(stickY), turnPower, yaw);
    }

    public void setHeadingHold(boolean on) {
        headingHold = on;
    }

    public boolean isHeadingHold() {
        return headingHold;
    }

    public boolean isHoldingHeading() {
        return holding;
    }

    public double getHoldCorrection() {
        return holdCorrection;
    }

    private void applyPowers(double x, double y, double rx, double yaw) {
        heading = fieldCentric ? yaw - headingOffset : 0;

        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

        double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        flWheel.setPower((rotY + rotX + rx) / denom);
        frWheel.setPower((rotY - rotX - rx) / denom);
        blWheel.setPower((rotY - rotX + rx) / denom);
        brWheel.setPower((rotY + rotX - rx) / denom);
    }

    public void resetHeading() {
        headingOffset = rawYaw();
    }

    private double rawYaw() {
        pinpoint.update();
        return RobotConfig.PINPOINT_HEADING_SIGN * pinpoint.getHeading(AngleUnit.RADIANS);
    }

    public double getYawRad() {
        return rawYaw();
    }

    /** How fast the robot is spinning, in degrees per second (from the Pinpoint, either direction). */
    public double getTurnRateDegPerSec() {
        return Math.abs(pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES));
    }

    public String getPinpointStatus() {
        return pinpoint.getDeviceStatus().name();
    }

    public double getHeadingDeg() {
        return Math.toDegrees(heading);
    }

    public void stop() {
        flWheel.setPower(0);
        frWheel.setPower(0);
        blWheel.setPower(0);
        brWheel.setPower(0);
    }

    public void adjustSpeed(double deltaPercent) {
        speedPercent = Math.max(10, Math.min(100, speedPercent + deltaPercent));
    }

    public void adjustTurnSpeed(double deltaPercent) {
        turnPercent = Math.max(10, Math.min(100, turnPercent + deltaPercent));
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
