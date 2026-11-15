package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.AimLock;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

@TeleOp(name = "Main TeleOp")
public class MainTeleOp extends OpMode {
    private static final double TRIGGER_THRESHOLD = 0.1;

    private static final String[] TARGET_NAMES = {
            "RED auto (upward CELL)", "BLUE auto (upward CELL)",
            "RED SCORING 30-33", "RED AUDIENCE 34-37", "BLUE SCORING 42-45", "BLUE AUDIENCE 38-41"};
    private static final VisionSubsystem.Alliance[] TARGET_ALLIANCE = {
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.BLUE,
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.RED,
            VisionSubsystem.Alliance.BLUE, VisionSubsystem.Alliance.BLUE};
    private static final int[] TARGET_CELL = {-1, -1, 0, 1, 3, 2};

    private enum AimMode { HOLD_LB, ALWAYS, OFF }

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final DriverMenu menu = new DriverMenu();
    private final AimLock aimLock = new AimLock();
    private boolean alwaysPaused = false;

    private int target = 0;
    private AimMode aimMode = AimMode.HOLD_LB;
    private boolean pollen = false;
    private int spot = 0;
    private double manualRpm = RobotConfig.SHOOTER_TARGET_RPM;
    private double rpmTrim = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        intake = new IntakeSubsystem(hardwareMap);
        indexer = new IndexerSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        applyTarget();

        double step = RobotConfig.SHOOTER_RPM_STEP;
        menu.add("Target", () -> TARGET_NAMES[target],
                        () -> { target = (target + 1) % TARGET_NAMES.length; applyTarget(); },
                        () -> { target = (target + TARGET_NAMES.length - 1) % TARGET_NAMES.length; applyTarget(); })
            .add("Auto-aim", () -> aimMode.name().replace('_', ' '),
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 1) % 3],
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 2) % 3])
            .add("Piece", () -> pollen ? "POLLEN" : "NECTAR",
                        () -> pollen = !pollen,
                        () -> pollen = !pollen)
            .add("Shot spot (Y)", this::spotName,
                        () -> spot = (spot + 1) % 4,
                        () -> spot = (spot + 3) % 4)
            .add("Manual RPM", () -> String.format("%.0f", manualRpm),
                        () -> manualRpm = Range.clip(manualRpm + step, 0, RobotConfig.SHOOTER_MAX_RPM),
                        () -> manualRpm = Range.clip(manualRpm - step, 0, RobotConfig.SHOOTER_MAX_RPM))
            .add("RPM trim", () -> String.format("%+.0f", rpmTrim),
                        () -> rpmTrim += step,
                        () -> rpmTrim -= step)
            .add("Indexer speed", () -> String.format("%.0f%%", indexer.getSpeedPercent()),
                        () -> indexer.adjustSpeed(RobotConfig.INDEX_SPEED_STEP),
                        () -> indexer.adjustSpeed(-RobotConfig.INDEX_SPEED_STEP))
            .add("Intake speed", () -> String.format("%.0f%%", intake.getSpeedPercent()),
                        () -> intake.adjustSpeed(10),
                        () -> intake.adjustSpeed(-10))
            .add("Drive speed", () -> String.format("%.0f%%", drive.getSpeedPercent()),
                        () -> drive.adjustSpeed(10),
                        () -> drive.adjustSpeed(-10))
            .add("Turn speed", () -> String.format("%.0f%%", drive.getTurnPercent()),
                        () -> drive.adjustTurnSpeed(10),
                        () -> drive.adjustTurnSpeed(-10))
            .add("Drive mode", () -> drive.isFieldCentric() ? "FIELD-centric" : "ROBOT-centric",
                        this::toggleDriveMode,
                        this::toggleDriveMode)
            .add("Aim offset (deg)", () -> String.format("%+.1f", RobotConfig.AIM_OFFSET_DEG),
                        () -> RobotConfig.AIM_OFFSET_DEG += 0.5,
                        () -> RobotConfig.AIM_OFFSET_DEG -= 0.5);
    }

    @Override
    public void init_loop() {
        menu.update(gamepad1);
        menu.show(telemetry);
        telemetry.update();
    }

    @Override
    public void start() {
        drive.resetHeading();
    }

    @Override
    public void loop() {
        menu.update(gamepad1);
        vision.update();
        targeting.update();

        if (gamepad1.xWasPressed()) alwaysPaused = !alwaysPaused;
        boolean aimWanted = (aimMode == AimMode.ALWAYS && !alwaysPaused)
                || (aimMode == AimMode.HOLD_LB && gamepad1.left_bumper);
        double yawRad = aimWanted ? drive.getYawRad() : 0;
        String pinpointStatus = aimWanted ? drive.getPinpointStatus() : "";
        double lockTurn = aimLock.update(aimWanted, targeting.hasTarget(), targeting.getAimErrorDeg(),
                targeting.getAimTurn(), yawRad, pinpointStatus.equals("READY"));
        if (aimLock.isLocked()) {
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, lockTurn);
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

        if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
            intake.in();
        } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
            intake.reverse();
        } else {
            intake.stop();
        }

        if (gamepad1.yWasPressed()) spot = (spot + 1) % 4;
        double baseRpm = spotRpm();
        if (aimWanted) baseRpm = DistanceRpm.rpmOr(targeting, baseRpm);
        shooter.setTargetRpm(baseRpm + rpmTrim);
        if (gamepad1.right_bumper) {
            shooter.spinUp();
        } else {
            shooter.stop();
        }
        shooter.update();

        if (gamepad1.a) {
            indexer.feed();
        } else if (gamepad1.b) {
            indexer.negfeed();
        } else {
            indexer.stop();
        }

        boolean ready = aimWanted && targeting.isAimed() && shooter.atSpeed();
        telemetry.addData("READY TO SHOOT", ready ? ">>> YES <<<" : "no");
        if (vision.hasTarget()) {
            telemetry.addData("DETECTED", ">>> %s, %d tag%s <<<", vision.cellName(), vision.getTagCount(),
                    vision.getTagCount() == 1 ? "" : "s");
        } else {
            telemetry.addData("DETECTED", "no - no %s tags in view", TARGET_NAMES[target]);
        }
        if (aimLock.isLocked()) {
            telemetry.addData("LOCKED", "%s   error %+.1f deg  %s",
                    vision.hasTarget() ? "on tags" : "holding heading (tags out of view)",
                    aimLock.getErrorDeg(),
                    Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED" : "");
        } else if (aimLock.gaveUp()) {
            telemetry.addData("LOCK", "hold STOPPED: turned away or Pinpoint not ready - check PINPOINT_HEADING_SIGN");
        } else if (aimMode == AimMode.ALWAYS && alwaysPaused) {
            telemetry.addData("LOCK", "paused (X to resume)");
        }
        if (aimWanted) {
            telemetry.addData("Pinpoint", "heading %.1f deg   %s  (turn LEFT = goes UP)",
                    Math.toDegrees(yawRad), pinpointStatus);
        }
        if (DistanceRpm.ENABLED && targeting.hasDistance()) {
            telemetry.addData("Distance (in)", "%.1f%s   table RPM %.0f", targeting.getDistanceIn(),
                    targeting.hasTarget() ? "" : " (last seen)", DistanceRpm.tableRpm(targeting.getDistanceIn()));
        }
        telemetry.addData("SHOT", "%s  %s", pollen ? "POLLEN" : "NECTAR", spotName());
        telemetry.addData("Shooter RPM", "target %.0f   L %.0f / R %.0f   %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.addData("Battery (V)", "%.2f      Loop %.0f ms", shooter.getVolts(), loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }

    private double spotRpm() {
        if (spot >= 3) return manualRpm;
        return (pollen ? RobotConfig.POLLEN_SPOT_RPMS : RobotConfig.NECTAR_SPOT_RPMS)[spot];
    }

    private String spotName() {
        if (spot >= 3) return "MANUAL (" + Math.round(manualRpm) + ")";
        return RobotConfig.SPOT_NAMES[spot] + " = " + Math.round(spotRpm());
    }

    private void applyTarget() {
        vision.setAlliance(TARGET_ALLIANCE[target]);
        vision.setFixedCell(TARGET_CELL[target]);
    }

    private void toggleDriveMode() {
        drive.setFieldCentric(!drive.isFieldCentric());
        drive.resetHeading();
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        indexer.stop();
        shooter.stop();
    }
}
