package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.util.AimLock;

import java.util.List;

@TeleOp(name = "Tag Align Test", group = "Tuning")
public class TagAlignTest extends OpMode {
    private static final String[] MODE_NAMES = {"BLUE AUDIENCE", "BLUE SCORING", "RED AUDIENCE", "RED SCORING"};
    private static final int[] MODE_FIRST_TAG = {38, 42, 34, 30};

    private DriveSubsystem drive;
    private Limelight3A limelight;

    private int mode = 0;
    private boolean alignOn = true;
    private final AimLock aimLock = new AimLock();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);

        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(RobotConfig.LIMELIGHT_PIPELINE);
        limelight.start();
    }

    @Override
    public void init_loop() {
        changeMode();
        telemetry.addData("MODE", "%s  (tags %s)   D-pad L/R to change", MODE_NAMES[mode], tagRange());
        telemetry.update();
    }

    @Override
    public void loop() {
        changeMode();
        if (gamepad1.bWasPressed()) alignOn = !alignOn;
        if (gamepad1.yWasPressed()) RobotConfig.AIM_TURN_DIRECTION = -RobotConfig.AIM_TURN_DIRECTION;

        int first = MODE_FIRST_TAG[mode];
        int count = 0;
        double sumTx = 0;
        StringBuilder seen = new StringBuilder();

        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> fiducials = result.getFiducialResults();
            if (fiducials != null) {
                for (FiducialResult fid : fiducials) {
                    int id = fid.getFiducialId();
                    if (id < first || id > first + 3) continue;
                    count++;
                    sumTx += fid.getTargetXDegrees();
                    seen.append(String.format("  ID %d   tx %+.1f   ty %+.1f%n",
                            id, fid.getTargetXDegrees(), fid.getTargetYDegrees()));
                }
            }
        }
        boolean detected = count > 0;
        double errorDeg = detected ? sumTx / count - RobotConfig.AIM_OFFSET_DEG : 0;
        double yawRad = drive.getYawRad();
        String pinpointStatus = drive.getPinpointStatus();
        double turn = aimLock.update(alignOn, detected, errorDeg, TargetingSubsystem.turnFor(errorDeg),
                yawRad, pinpointStatus.equals("READY"));
        if (aimLock.isLocked()) {
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, turn);
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

        telemetry.addData("MODE", "%s  (tags %s)   D-pad L/R", MODE_NAMES[mode], tagRange());
        telemetry.addData("Auto-align", "%s  (B toggles)", alignOn ? "ON" : "OFF");
        telemetry.addLine();
        if (detected) {
            telemetry.addData("DETECTED", ">>> %d tag%s <<<", count, count == 1 ? "" : "s");
            telemetry.addLine(seen.toString());
        } else {
            telemetry.addData("DETECTED", "no - none of tags %s in view", tagRange());
        }
        if (aimLock.isLocked()) {
            telemetry.addData("LOCKED", "%s   error %+.1f deg  %s",
                    detected ? "on tags" : "holding heading (tags out of view)", aimLock.getErrorDeg(),
                    Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED" : "");
            telemetry.addData("Turn power", "%+.3f", turn);
        } else if (aimLock.gaveUp()) {
            telemetry.addData("LOCK", "hold STOPPED: turned away or Pinpoint not ready - check PINPOINT_HEADING_SIGN");
        }
        telemetry.addData("Pinpoint", "heading %.1f deg   %s  (turn LEFT = goes UP)",
                Math.toDegrees(yawRad), pinpointStatus);
        telemetry.addData("AIM_TURN_DIRECTION", "%.0f  (Y flips)", RobotConfig.AIM_TURN_DIRECTION);
        telemetry.update();
    }

    private void changeMode() {
        if (gamepad1.dpadRightWasPressed()) mode = (mode + 1) % MODE_NAMES.length;
        if (gamepad1.dpadLeftWasPressed()) mode = (mode + MODE_NAMES.length - 1) % MODE_NAMES.length;
    }

    private String tagRange() {
        return MODE_FIRST_TAG[mode] + "-" + (MODE_FIRST_TAG[mode] + 3);
    }

    @Override
    public void stop() {
        drive.stop();
        limelight.stop();
    }
}
