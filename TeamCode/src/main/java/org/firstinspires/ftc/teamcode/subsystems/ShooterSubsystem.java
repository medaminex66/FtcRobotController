package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

public class ShooterSubsystem {
    private final DcMotorEx left, right;
    private final VoltageSensor battery;
    private final ElapsedTime timer = new ElapsedTime();
    private double targetRpm = RobotConfig.SHOOTER_TARGET_RPM;
    private boolean spinning = false;
    private double volts = RobotConfig.SHOOTER_NOMINAL_VOLTS;

    private final MotorLoop leftLoop = new MotorLoop();
    private final MotorLoop rightLoop = new MotorLoop();

    /**
     * PIDF values for ONE OpMode (e.g. an auto's INIT menu). They only live in this
     * ShooterSubsystem object, so changing them never touches RobotConfig / TeleOp.
     * kF scales the tuned kV of each side (1.0 = RobotConfig's kV).
     */
    public static class Gains {
        public double kP = RobotConfig.SHOOTER_KP;
        public double kI = RobotConfig.SHOOTER_KI;
        public double kD = RobotConfig.SHOOTER_KD;
        public double kF = 1.0;
    }

    private Gains gains = null; // null = use RobotConfig (live, so the tuning OpModes still work)

    public void setGains(Gains gains) {
        this.gains = gains;
    }

    public ShooterSubsystem(HardwareMap hardwareMap) {
        left = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_LEFT);
        right = hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_RIGHT);
        battery = hardwareMap.voltageSensor.iterator().next();

        left.setDirection(RobotConfig.SHOOTER_LEFT_DIRECTION);
        right.setDirection(RobotConfig.SHOOTER_RIGHT_DIRECTION);

        for (DcMotorEx m : new DcMotorEx[]{left, right}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void update() {
        double dt = timer.seconds();
        timer.reset();

        volts = 0.9 * volts + 0.1 * battery.getVoltage();

        double target = spinning ? targetRpm : 0;
        double kP = gains != null ? gains.kP : RobotConfig.SHOOTER_KP;
        double kI = gains != null ? gains.kI : RobotConfig.SHOOTER_KI;
        double kD = gains != null ? gains.kD : RobotConfig.SHOOTER_KD;
        double kF = gains != null ? gains.kF : 1.0;
        left.setPower(leftLoop.calculate(target, getLeftRpm(),
                RobotConfig.SHOOTER_LEFT_KS, RobotConfig.SHOOTER_LEFT_KV * kF, kP, kI, kD, dt, volts));
        right.setPower(rightLoop.calculate(target, getRightRpm(),
                RobotConfig.SHOOTER_RIGHT_KS, RobotConfig.SHOOTER_RIGHT_KV * kF, kP, kI, kD, dt, volts));
    }

    public void spinUp() {
        spinning = true;
    }

    public void stop() {
        spinning = false;
        leftLoop.reset();
        rightLoop.reset();
        left.setPower(0);
        right.setPower(0);
    }

    public void setTargetRpm(double rpm) {
        targetRpm = Range.clip(rpm, 0, RobotConfig.SHOOTER_MAX_RPM);
    }

    public void adjustRpm(double delta) {
        setTargetRpm(targetRpm + delta);
    }

    public boolean isSpinning() {
        return spinning;
    }

    public boolean atSpeed() {
        return spinning
                && Math.abs(getLeftRpm() - targetRpm) < RobotConfig.SHOOTER_RPM_TOLERANCE
                && Math.abs(getRightRpm() - targetRpm) < RobotConfig.SHOOTER_RPM_TOLERANCE;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getLeftRpm() {
        return left.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
    }

    public double getRightRpm() {
        return right.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
    }

    public double getLeftPower() {
        return leftLoop.lastPower;
    }

    public double getRightPower() {
        return rightLoop.lastPower;
    }

    public double getVolts() {
        return volts;
    }

    public double getLeftAmps() {
        return left.getCurrent(CurrentUnit.AMPS);
    }

    public double getRightAmps() {
        return right.getCurrent(CurrentUnit.AMPS);
    }

    public void setRawPower(double power) {
        spinning = false;
        left.setPower(power);
        right.setPower(power);
    }

    private static class MotorLoop {
        double integral = 0;
        double lastError = 0;
        double lastPower = 0;

        double calculate(double target, double measured, double kS, double kV,
                         double kP, double kI, double kD, double dt, double volts) {
            if (target <= 0) {
                reset();
                return 0;
            }
            double error = target - measured;

            if (Math.abs(error) < RobotConfig.SHOOTER_I_ZONE_RPM) {
                integral += error * dt;
            }

            if (kI > 0) {
                double maxIntegral = RobotConfig.SHOOTER_I_MAX_POWER / kI;
                integral = Range.clip(integral, -maxIntegral, maxIntegral);
            }
            double derivative = dt > 0 ? (error - lastError) / dt : 0;
            lastError = error;

            double power = kS + kV * target
                    + kP * error
                    + kI * integral
                    + kD * derivative;
            power *= RobotConfig.SHOOTER_NOMINAL_VOLTS / volts;

            lastPower = Range.clip(power, 0, 1);
            return lastPower;
        }

        void reset() {
            integral = 0; // otherwise the next spin-up starts with old I power and overshoots
            lastError = 0;
            lastPower = 0;
        }
    }
}
