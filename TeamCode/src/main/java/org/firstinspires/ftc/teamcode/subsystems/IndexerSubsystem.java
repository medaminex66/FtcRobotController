package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class IndexerSubsystem {
    private final DcMotorEx motor;
    private boolean feeding = false;
    private double speedPercent = 100;
    private double targetTps = 0;
    private boolean velocityMode = false;

    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private double runDirection = 0;
    private boolean unjamming = false;
    private final ElapsedTime unjamTimer = new ElapsedTime();
    private boolean jamEvent = false;
    private int jamCount = 0;

    public IndexerSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, RobotConfig.INDEXER);
        motor.setDirection(RobotConfig.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (RobotConfig.INDEXER_USE_VELOCITY) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            velocityMode = true;
            applyPidf();
        } else {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
    }

    public void applyPidf() {
        double f = 32767.0 / RobotConfig.INDEXER_MAX_TPS;
        double p = RobotConfig.INDEXER_P_SCALE * f;
        double i = 0.1 * p;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, i, 0, f));
    }

    public void feed() {
        run(RobotConfig.INDEX_POWER);
        feeding = true;
    }

    public void negfeed() {
        run(RobotConfig.NEGINDEX_POWER);
        feeding = false;
    }

    private void run(double direction) {
        if (direction != runDirection) {
            runDirection = direction;
            runTimer.reset();
            stillTimer.reset();
            unjamming = false;
        }
        double fraction = direction * speedPercent / 100.0;

        if (unjamming) {
            if (unjamTimer.seconds() < RobotConfig.INDEXER_UNJAM_BACK_S) {
                runRawPower(-Math.signum(direction) * RobotConfig.INDEXER_UNJAM_POWER);
                return;
            }
            unjamming = false;
            runTimer.reset();
            stillTimer.reset();
        }
        if (RobotConfig.INDEXER_JAM_DETECT && fraction != 0 && checkJam()) {
            unjamming = true;
            unjamTimer.reset();
            jamEvent = true;
            jamCount++;
            runRawPower(-Math.signum(direction) * RobotConfig.INDEXER_UNJAM_POWER);
            return;
        }
        if (RobotConfig.INDEXER_USE_VELOCITY) {
            useVelocityMode();
            targetTps = fraction * RobotConfig.INDEXER_SPEED_FRACTION * RobotConfig.INDEXER_MAX_TPS;
            motor.setVelocity(targetTps);
        } else {
            targetTps = 0;
            motor.setPower(fraction);
        }
    }

    private boolean checkJam() {
        if (runTimer.seconds() < RobotConfig.INDEXER_JAM_GRACE_S
                || Math.abs(motor.getVelocity()) > RobotConfig.INDEXER_JAM_MIN_TPS) {
            stillTimer.reset();
            return false;
        }
        return stillTimer.seconds() > RobotConfig.INDEXER_JAM_TIME_S;
    }

    public boolean isJammed() {
        return unjamming;
    }

    public int getJamCount() {
        return jamCount;
    }

    public boolean consumeJamEvent() {
        boolean e = jamEvent;
        jamEvent = false;
        return e;
    }

    public void runRawPower(double power) {
        if (velocityMode) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            velocityMode = false;
        }
        targetTps = 0;
        motor.setPower(power);
    }

    public void useVelocityMode() {
        if (!velocityMode) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            velocityMode = true;
            applyPidf();
        }
    }

    public void adjustSpeed(double deltaPercent) {
        speedPercent = Range.clip(speedPercent + deltaPercent, 0, 100);
    }

    public double getSpeedPercent() {
        return speedPercent;
    }

    public double getVelocityTps() {
        return motor.getVelocity();
    }

    public double getTargetTps() {
        return targetTps;
    }

    public void stop() {
        runRawPower(0);
        targetTps = 0;
        feeding = false;
        runDirection = 0;
        unjamming = false;
    }

    public boolean isFeeding() {
        return feeding;
    }
}
