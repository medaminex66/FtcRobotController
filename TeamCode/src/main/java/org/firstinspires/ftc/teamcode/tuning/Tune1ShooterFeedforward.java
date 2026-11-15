package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "Tune 1: Shooter Feedforward", group = "Tuning")
public class Tune1ShooterFeedforward extends LinearOpMode {
    private static final double[] STEP_POWERS = {0.30, 0.45, 0.60, 0.75};
    private static final double MOVING_RPM = 60;

    private ShooterSubsystem shooter;
    private VoltageSensor battery;

    @Override
    public void runOpMode() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        shooter = new ShooterSubsystem(hardwareMap);
        battery = hardwareMap.voltageSensor.iterator().next();

        telemetry.addLine("TUNE 1: Shooter Feedforward");
        telemetry.addLine("Take all balls out of the robot.");
        telemetry.addLine("Press PLAY, then A to start. Press B any time to stop.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive() && !gamepad1.a) {
            telemetry.addLine("Press A to start the test (about 20 seconds).");
            telemetry.addData("Battery (V)", "%.2f", battery.getVoltage());
            telemetry.update();
        }

        double rampKsLeft = -1, rampKsRight = -1;
        double power = 0;
        while (opModeIsActive() && !gamepad1.b && (rampKsLeft < 0 || rampKsRight < 0) && power < 0.3) {
            shooter.setRawPower(power);
            sleep(40);
            double eq = power * battery.getVoltage() / RobotConfig.SHOOTER_NOMINAL_VOLTS;
            if (rampKsLeft < 0 && shooter.getLeftRpm() > MOVING_RPM) rampKsLeft = eq;
            if (rampKsRight < 0 && shooter.getRightRpm() > MOVING_RPM) rampKsRight = eq;
            telemetry.addLine("Part 1/2: ramping up slowly...");
            telemetry.addData("Power", "%.3f", power);
            telemetry.addData("Left / Right RPM", "%.0f / %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
            telemetry.update();
            power += 0.002;
        }
        shooter.setRawPower(0);
        waitForSpinDown();

        int n = STEP_POWERS.length;
        double[] eqPower = new double[n], rpmLeft = new double[n], rpmRight = new double[n];
        for (int i = 0; i < n && opModeIsActive() && !gamepad1.b; i++) {
            shooter.setRawPower(STEP_POWERS[i]);
            ElapsedTime t = new ElapsedTime();
            double sumL = 0, sumR = 0, sumV = 0;
            int samples = 0;
            while (opModeIsActive() && !gamepad1.b && t.seconds() < 3.5) {
                if (t.seconds() > 2.5) {
                    sumL += shooter.getLeftRpm();
                    sumR += shooter.getRightRpm();
                    sumV += battery.getVoltage();
                    samples++;
                }
                telemetry.addLine(String.format("Part 2/2: step %d of %d (power %.2f)", i + 1, n, STEP_POWERS[i]));
                telemetry.addData("Left / Right RPM", "%.0f / %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
                telemetry.update();
                sleep(20);
            }
            if (samples > 0) {
                rpmLeft[i] = sumL / samples;
                rpmRight[i] = sumR / samples;
                eqPower[i] = STEP_POWERS[i] * (sumV / samples) / RobotConfig.SHOOTER_NOMINAL_VOLTS;
            }
        }
        shooter.setRawPower(0);

        double[] fitL = fitLine(rpmLeft, eqPower);
        double[] fitR = fitLine(rpmRight, eqPower);

        while (opModeIsActive()) {
            telemetry.addLine("=== RESULTS: copy into RobotConfig.java ===");
            telemetry.addLine(String.format("SHOOTER_LEFT_KS  = %.4f", Math.max(0, fitL[0])));
            telemetry.addLine(String.format("SHOOTER_LEFT_KV  = %.7f", fitL[1]));
            telemetry.addLine(String.format("SHOOTER_RIGHT_KS = %.4f", Math.max(0, fitR[0])));
            telemetry.addLine(String.format("SHOOTER_RIGHT_KV = %.7f", fitR[1]));
            telemetry.addLine();
            telemetry.addLine("Checks:");
            telemetry.addData("Ramp kS left / right", "%.4f / %.4f", rampKsLeft, rampKsRight);
            telemetry.addData("Line fit quality R^2 L / R", "%.4f / %.4f", fitL[2], fitR[2]);
            telemetry.addLine("R^2 should be above 0.99. Left and right kV should be close.");
            telemetry.addLine("A negative RPM below means that motor's direction is wrong.");
            for (int i = 0; i < n; i++) {
                telemetry.addLine(String.format("  power %.2f (12V eq %.3f): L %.0f  R %.0f rpm",
                        STEP_POWERS[i], eqPower[i], rpmLeft[i], rpmRight[i]));
            }
            telemetry.update();
        }
    }

    private void waitForSpinDown() {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < 6
                && (shooter.getLeftRpm() > 30 || shooter.getRightRpm() > 30)) {
            telemetry.addLine("Waiting for the wheels to stop...");
            telemetry.update();
            sleep(50);
        }
    }
    private static double[] fitLine(double[] x, double[] y) {
        int n = x.length;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sx += x[i];
            sy += y[i];
            sxx += x[i] * x[i];
            sxy += x[i] * y[i];
        }
        double denom = n * sxx - sx * sx;
        if (denom == 0) return new double[]{0, 0, 0};
        double b = (n * sxy - sx * sy) / denom;
        double a = (sy - b * sx) / n;

        double meanY = sy / n, ssTot = 0, ssRes = 0;
        for (int i = 0; i < n; i++) {
            double pred = a + b * x[i];
            ssTot += (y[i] - meanY) * (y[i] - meanY);
            ssRes += (y[i] - pred) * (y[i] - pred);
        }
        double r2 = ssTot > 0 ? 1 - ssRes / ssTot : 0;
        return new double[]{a, b, r2};
    }
}
