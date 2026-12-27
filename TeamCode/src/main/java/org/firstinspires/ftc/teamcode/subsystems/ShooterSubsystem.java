package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class ShooterSubsystem {
    public static class Pidf {
        public double kP, kI, kD, kF;

        public void set(double... pidf) {
            kP = pidf[0];
            kI = pidf[1];
            kD = pidf[2];
            kF = pidf[3];
        }
    }

    public static class Gains {
        public final Pidf left = new Pidf();
        public final Pidf right = new Pidf();

        public Gains(double[] left, double[] right) {
            this.left.set(left);
            this.right.set(right);
        }
    }

    private static class Wheel {
        final DcMotorEx motor;
        final Pidf sent = new Pidf();
        double sentVelocity = -1;

        Wheel(DcMotorEx motor, DcMotor.Direction direction) {
            this.motor = motor;
            motor.setDirection(direction);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setPower(0);
        }

        void run(Pidf pidf, double ticksPerSecond) {
            if (sentVelocity < 0 || pidf.kP != sent.kP || pidf.kI != sent.kI
                    || pidf.kD != sent.kD || pidf.kF != sent.kF) {
                motor.setVelocityPIDFCoefficients(pidf.kP, pidf.kI, pidf.kD, pidf.kF);
                sent.set(pidf.kP, pidf.kI, pidf.kD, pidf.kF);
            }
            if (ticksPerSecond != sentVelocity) {
                motor.setVelocity(ticksPerSecond);
                sentVelocity = ticksPerSecond;
            }
        }

        double rpm() {
            return motor.getVelocity() * 60.0 / RobotConfig.SHOOTER_TICKS_PER_REV;
        }
    }

    private final Wheel left, right;
    private final VoltageSensor battery;
    private Gains gains = new Gains(RobotConfig.NECTAR_LEFT_PIDF, RobotConfig.NECTAR_RIGHT_PIDF);
    private double targetRpm = 0;
    private double volts = RobotConfig.SHOOTER_NOMINAL_VOLTS;
    private boolean spinning = false;
    private boolean velocityMode = false;
    private boolean ready = false;
    private boolean recovering = false;
    private boolean wasAtSpeed = false;
    private boolean pausing = false;
    private double shotDrop = 0;
    private double readyLeft = 0, readyRight = 0;
    private int shots = 0;
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime recoverTimer = new ElapsedTime();

    public ShooterSubsystem(HardwareMap hardwareMap) {
        left = new Wheel(hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_LEFT), RobotConfig.SHOOTER_LEFT_DIRECTION);
        right = new Wheel(hardwareMap.get(DcMotorEx.class, RobotConfig.SHOOTER_RIGHT), RobotConfig.SHOOTER_RIGHT_DIRECTION);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    public void update() {
        volts = 0.9 * volts + 0.1 * battery.getVoltage();
        if (!spinning || targetRpm <= 0) {
            if (velocityMode) coast(0);
            return;
        }
        if (!velocityMode) setMode(true);
        double ticksPerSecond = targetRpm * RobotConfig.SHOOTER_TICKS_PER_REV / 60.0;
        left.run(gains.left, ticksPerSecond);
        right.run(gains.right, ticksPerSecond);
        updateReady();
    }

    private void updateReady() {
        double l = Math.min(left.rpm(), targetRpm), r = Math.min(right.rpm(), targetRpm);
        if (!ready) {
            if (atSpeed() || spinUpTimer.seconds() >= RobotConfig.SHOOTER_FEED_MAX_WAIT_S) skipWait();
        } else if (recovering) {
            boolean back = readyLeft - l < RobotConfig.SHOOTER_RPM_TOLERANCE
                    && readyRight - r < RobotConfig.SHOOTER_RPM_TOLERANCE;
            if (back || recoverTimer.seconds() >= RobotConfig.SHOOTER_RECOVER_MAX_S) {
                recovering = false;
                pausing = false;
                readyLeft = l;
                readyRight = r;
            }
        } else {
            readyLeft = Math.max(readyLeft, l);
            readyRight = Math.max(readyRight, r);
            if (atSpeed()) wasAtSpeed = true;
            double limit = shotDrop > 0 ? shotDrop : RobotConfig.SHOOTER_SHOT_DIP_RPM;
            if (readyLeft - l > limit || readyRight - r > limit) {
                shots++;
                recovering = true;
                pausing = shotDrop > 0 && wasAtSpeed;
                wasAtSpeed = false;
                recoverTimer.reset();
            }
        }
    }

    public void setGains(Gains gains) {
        this.gains = gains;
    }

    public void setShotDrop(double rpm) {
        shotDrop = rpm;
    }

    public void setTargetRpm(double rpm) {
        rpm = Range.clip(rpm, 0, RobotConfig.SHOOTER_MAX_RPM);
        if (Math.abs(rpm - targetRpm) >= RobotConfig.SHOOTER_RPM_TOLERANCE) waitForSpeed();
        targetRpm = rpm;
    }

    public void spinUp() {
        if (!spinning) waitForSpeed();
        spinning = true;
    }

    public void stop() {
        setRawPower(0);
    }

    public void setRawPower(double power) {
        spinning = false;
        coast(power);
    }

    public void skipWait() {
        if (ready) return;
        ready = true;
        recovering = false;
        readyLeft = Math.min(left.rpm(), targetRpm);
        readyRight = Math.min(right.rpm(), targetRpm);
    }

    private void waitForSpeed() {
        ready = false;
        recovering = false;
        pausing = false;
        wasAtSpeed = false;
        spinUpTimer.reset();
    }

    private void coast(double power) {
        if (velocityMode) setMode(false);
        left.motor.setPower(power);
        right.motor.setPower(power);
    }

    private void setMode(boolean velocity) {
        velocityMode = velocity;
        for (Wheel w : new Wheel[]{left, right}) {
            w.motor.setMode(velocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            w.sentVelocity = -1;
        }
    }

    public boolean isSpinning() {
        return spinning;
    }

    public boolean atSpeed() {
        return spinning
                && Math.abs(left.rpm() - targetRpm) < RobotConfig.SHOOTER_RPM_TOLERANCE
                && Math.abs(right.rpm() - targetRpm) < RobotConfig.SHOOTER_RPM_TOLERANCE;
    }

    public boolean readyToFeed() {
        return spinning && ready && !pausing;
    }

    public boolean isRecovering() {
        return recovering;
    }

    public int getShots() {
        return shots;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getLeftRpm() {
        return left.rpm();
    }

    public double getRightRpm() {
        return right.rpm();
    }

    public double getVolts() {
        return volts;
    }
}
