package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@TeleOp
public class DriveBase extends OpMode {
    private DcMotor FRwheel, FLwheel, BRwheel, BLwheel;
    private GoBildaPinpointDriver pinpoint;

    private static final double DEADZONE = 0.09;
    private static final double TURN_SCALE = 0.7;

    @Override
    public void init() {
        FRwheel = hardwareMap.get(DcMotor.class, "FRwheel");
        FLwheel = hardwareMap.get(DcMotor.class, "FLwheel");
        BRwheel = hardwareMap.get(DcMotor.class, "BRwheel");
        BLwheel = hardwareMap.get(DcMotor.class, "BLwheel");

        FRwheel.setDirection(DcMotorSimple.Direction.REVERSE);
        BRwheel.setDirection(DcMotorSimple.Direction.REVERSE);

        for (DcMotor m : new DcMotor[]{FRwheel, FLwheel, BRwheel, BLwheel}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");
        pinpoint.resetPosAndIMU();
    }

    @Override
    public void start() {
        pinpoint.setHeading(0, AngleUnit.RADIANS);
    }

    @Override
    public void loop() {
        if (gamepad1.options) {
            pinpoint.setHeading(0, AngleUnit.RADIANS);
        }

        pinpoint.update();
        double heading = RobotConfig.PINPOINT_HEADING_SIGN * pinpoint.getHeading(AngleUnit.RADIANS);

        double x = applyDeadzone(Math.pow(-gamepad1.left_stick_x, 3));
        double y = applyDeadzone(Math.pow(-gamepad1.left_stick_y, 3));
        double rx = applyDeadzone(Math.pow(gamepad1.right_stick_x, 3)) * TURN_SCALE;

        double rotX = x * Math.cos(-heading) - y * Math.sin(-heading);
        double rotY = x * Math.sin(-heading) + y * Math.cos(-heading);

        double denom = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        FLwheel.setPower((rotY + rotX + rx) / denom);
        FRwheel.setPower((rotY - rotX - rx) / denom);
        BLwheel.setPower((rotY - rotX + rx) / denom);
        BRwheel.setPower((rotY + rotX - rx) / denom);

        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(heading));
        telemetry.update();
    }

    @Override
    public void stop() {
        FLwheel.setPower(0);
        FRwheel.setPower(0);
        BLwheel.setPower(0);
        BRwheel.setPower(0);
    }

    private static double applyDeadzone(double v) {
        return (Math.abs(v) < DEADZONE) ? 0.0 : v;
    }
}
