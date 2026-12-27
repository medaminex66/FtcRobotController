package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.LiveTuner;

@TeleOp(name = "Tune 4: Limelight Align Test", group = "Tuning")
public class Tune4LimelightAlign extends OpMode {
    private DriveSubsystem drive;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final LiveTuner tuner = new LiveTuner();

    private final ElapsedTime aimTimer = new ElapsedTime();
    private final ElapsedTime inToleranceTimer = new ElapsedTime();
    private boolean wasAiming = false, settled = false, wasInTolerance = false;
    private double startSign = 0, overshootDeg = 0, settleMs = 0;

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);

        tuner.add("AIM_KP", () -> RobotConfig.AIM_KP, v -> RobotConfig.AIM_KP = v, 0.002)
             .add("AIM_KD", () -> RobotConfig.AIM_KD, v -> RobotConfig.AIM_KD = v, 0.0005)
             .add("AIM_KS", () -> RobotConfig.AIM_KS, v -> RobotConfig.AIM_KS = v, 0.01)
             .add("AIM_MAX_TURN", () -> RobotConfig.AIM_MAX_TURN, v -> RobotConfig.AIM_MAX_TURN = v, 0.05)
             .add("AIM_TOLERANCE_DEG", () -> RobotConfig.AIM_TOLERANCE_DEG, v -> RobotConfig.AIM_TOLERANCE_DEG = v, 0.25)
             .add("AIM_OFFSET_DEG", () -> RobotConfig.AIM_OFFSET_DEG, v -> RobotConfig.AIM_OFFSET_DEG = v, 0.5);
    }

    @Override
    public void init_loop() {
        if (gamepad1.x) vision.setAlliance(VisionSubsystem.Alliance.BLUE);
        if (gamepad1.b) vision.setAlliance(VisionSubsystem.Alliance.RED);
        telemetry.addData("Alliance", "%s   (X = blue, B = red)", vision.getAlliance());
        telemetry.update();
    }

    @Override
    public void start() {
        drive.resetHeading();
        gamepad1.xWasPressed();
        gamepad1.bWasPressed();
    }

    @Override
    public void loop() {
        vision.update();
        targeting.update();
        tuner.update(gamepad1);
        if (gamepad1.yWasPressed()) RobotConfig.AIM_TURN_DIRECTION = -RobotConfig.AIM_TURN_DIRECTION;

        boolean aiming = gamepad1.left_bumper && targeting.hasTarget();
        double turn = 0;
        if (aiming) {
            turn = targeting.getAimTurn();
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, turn);
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }
        measure(aiming);

        telemetry.addData("Vision", vision.hasTarget()
                ? String.format("%s, %d tags", vision.cellName(), vision.getTagCount())
                : "NO TAGS - point the camera at our CELL");
        if (targeting.hasTarget()) {
            telemetry.addData("tx / aim offset (deg)", "%+.2f / %+.1f", vision.getTxDeg(), vision.getAimOffsetDeg());
            telemetry.addData("Aim error (deg)", "%+.2f  %s", targeting.getAimErrorDeg(),
                    targeting.isAimed() ? "ALIGNED" : "");
            telemetry.addData("Turn power", "%+.3f", turn);
            telemetry.addData("Distance (in)", "%.1f", targeting.getDistanceIn());
        }
        telemetry.addData("Settle time (ms)", "%.0f", settleMs);
        telemetry.addData("Overshoot (deg)", "%.1f", overshootDeg);
        telemetry.addData("AIM_TURN_DIRECTION", "%.0f  (Y flips)", RobotConfig.AIM_TURN_DIRECTION);
        telemetry.addLine();
        tuner.show(telemetry);
        telemetry.update();
    }

    private void measure(boolean aiming) {
        if (!aiming) {
            wasAiming = false;
            return;
        }
        double errDeg = targeting.getAimErrorDeg();
        if (!wasAiming) {
            wasAiming = true;
            settled = false;
            wasInTolerance = false;
            aimTimer.reset();
            startSign = Math.signum(errDeg);
            overshootDeg = 0;
        }
        if (Math.signum(errDeg) == -startSign) overshootDeg = Math.max(overshootDeg, Math.abs(errDeg));

        boolean inTol = Math.abs(errDeg) < RobotConfig.AIM_TOLERANCE_DEG;
        if (inTol && !wasInTolerance) inToleranceTimer.reset();
        wasInTolerance = inTol;
        if (!settled && inTol && inToleranceTimer.seconds() > 0.25) {
            settled = true;
            settleMs = aimTimer.milliseconds() - 250;
        }
    }

    @Override
    public void stop() {
        drive.stop();
    }
}
