package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.Range;

public class IndexerSubsystem {
    private final DcMotorEx motor;
    private boolean feeding = false;
    private double speedPercent = 100;
    private double targetTps = 0;

    public IndexerSubsystem(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, RobotConfig.INDEXER);
        motor.setDirection(RobotConfig.INDEXER_DIRECTION);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        if (RobotConfig.INDEXER_USE_VELOCITY) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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
        double fraction = direction * speedPercent / 100.0;
        if (RobotConfig.INDEXER_USE_VELOCITY) {
            targetTps = fraction * RobotConfig.INDEXER_SPEED_FRACTION * RobotConfig.INDEXER_MAX_TPS;
            motor.setVelocity(targetTps);
        } else {
            targetTps = 0;
            motor.setPower(fraction);
        }
    }

    public void runRawPower(double power) {
        if (motor.getMode() != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        targetTps = 0;
        motor.setPower(power);
    }

    public void useVelocityMode() {
        if (motor.getMode() != DcMotor.RunMode.RUN_USING_ENCODER) {
            motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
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
        if (RobotConfig.INDEXER_USE_VELOCITY && motor.getMode() == DcMotor.RunMode.RUN_USING_ENCODER) {
            motor.setVelocity(0);
        }
        motor.setPower(0);
        targetTps = 0;
        feeding = false;
    }

    public boolean isFeeding() {
        return feeding;
    }
}
