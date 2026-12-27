package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

public class IndexerSubsystem {
    private final DcMotorEx motor;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime stillTimer = new ElapsedTime();
    private final ElapsedTime unjamTimer = new ElapsedTime();
    private double speedPercent = 100;
    private double runDirection = 0;
    private boolean velocityMode = false;
    private boolean feeding = false;
    private boolean unjamming = false;
    private boolean jamEvent = false;
    private double jamGraceS = RobotConfig.INDEXER_JAM_GRACE_S;
    private double jamTimeS = RobotConfig.INDEXER_JAM_TIME_S;

    public IndexerSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, RobotConfig.INDEXER);
        motor.setDirection(RobotConfig.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        useVelocityMode();
    }

    public void useAutoJamWait() {
        jamGraceS = RobotConfig.AUTO_INDEXER_JAM_GRACE_S;
        jamTimeS = RobotConfig.AUTO_INDEXER_JAM_TIME_S;
    }

    public void feed() {
        run(RobotConfig.INDEX_POWER);
        feeding = true;
    }

    public void negfeed() {
        run(RobotConfig.NEGINDEX_POWER);
        feeding = false;
    }

    public void stop() {
        runRawPower(0);
        feeding = false;
        runDirection = 0;
        unjamming = false;
    }

    private void run(double direction) {
        if (direction != runDirection) {
            runDirection = direction;
            restartJamCheck();
        }
        if (unjamming && unjamTimer.seconds() >= RobotConfig.INDEXER_UNJAM_BACK_S) restartJamCheck();

        double fraction = direction * speedPercent / 100.0;
        if (!unjamming && fraction != 0 && checkJam()) {
            unjamming = true;
            jamEvent = true;
            unjamTimer.reset();
        }
        if (unjamming) {
            runRawPower(-Math.signum(direction) * RobotConfig.INDEXER_UNJAM_POWER);
            return;
        }
        useVelocityMode();
        motor.setVelocity(fraction * RobotConfig.INDEXER_SPEED_FRACTION * RobotConfig.INDEXER_MAX_TPS);
    }

    private void restartJamCheck() {
        unjamming = false;
        runTimer.reset();
        stillTimer.reset();
    }

    private boolean checkJam() {
        if (runTimer.seconds() < jamGraceS
                || Math.abs(motor.getVelocity()) > RobotConfig.INDEXER_JAM_MIN_TPS) {
            stillTimer.reset();
            return false;
        }
        return stillTimer.seconds() > jamTimeS;
    }

    private void runRawPower(double power) {
        if (velocityMode) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            velocityMode = false;
        }
        motor.setPower(power);
    }

    private void useVelocityMode() {
        if (velocityMode) return;
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        velocityMode = true;
        double f = 32767.0 / RobotConfig.INDEXER_MAX_TPS;
        double p = RobotConfig.INDEXER_P_SCALE * f;
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(p, 0.1 * p, 0, f));
    }

    public void setSpeed(double percent) {
        speedPercent = Range.clip(percent, 0, 100);
    }

    public double getSpeedPercent() {
        return speedPercent;
    }

    public double getTravel() {
        return Math.signum(RobotConfig.INDEX_POWER) * motor.getCurrentPosition();
    }

    public boolean isFeeding() {
        return feeding;
    }

    public boolean isJammed() {
        return unjamming;
    }

    public boolean consumeJamEvent() {
        boolean e = jamEvent;
        jamEvent = false;
        return e;
    }
}
