package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.AimLock;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

public abstract class TuneShooterPiece extends OpMode {
    private static final String[] TARGET_NAMES = {
            "RED auto (upward CELL)", "BLUE auto (upward CELL)",
            "RED SCORING 30-33", "RED AUDIENCE 34-37", "BLUE SCORING 42-45", "BLUE AUDIENCE 38-41"};
    private static final VisionSubsystem.Alliance[] TARGET_ALLIANCE = {
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.BLUE,
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.RED,
            VisionSubsystem.Alliance.BLUE, VisionSubsystem.Alliance.BLUE};
    private static final int[] TARGET_CELL = {-1, -1, 0, 1, 3, 2};
    private static final double[] STEPS = {0.0001, 0.0005, 0.001, 0.005};

    private final ShooterTune.Piece piece;
    private ShooterTune tune;

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final DriverMenu menu = new DriverMenu();
    private final AimLock aimLock = new AimLock();
    private int target = 0;
    private int step = 1;

    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime dipTimer = new ElapsedTime();
    private final ElapsedTime calmTimer = new ElapsedTime();
    private boolean waitingForSpeed = false, inDip = false;
    private double spinUpMs = 0, recoveryMs = 0, dipLowest = 0, lowestThisDip = 0;
    private double avgErrLeft = 0, avgErrRight = 0, worstRecoveryMs = 0;
    private int shots = 0;

    protected TuneShooterPiece(ShooterTune.Piece piece) {
        this.piece = piece;
    }

    private boolean pollen() {
        return piece == ShooterTune.Piece.POLLEN;
    }

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        intake = new IntakeSubsystem(hardwareMap);
        indexer = new IndexerSubsystem(hardwareMap);
        indexer.adjustSpeed((pollen() ? RobotConfig.POLLEN_INDEXER_PERCENT : RobotConfig.NECTAR_INDEXER_PERCENT)
                - indexer.getSpeedPercent());
        shooter = new ShooterSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        applyTarget();
        tune = ShooterTune.load(piece);

        menu.add("Step size (for P / I / D)", () -> String.format("%.4f", STEPS[step]),
                        () -> step = Math.min(step + 1, STEPS.length - 1),
                        () -> step = Math.max(step - 1, 0))
            .add("kP", () -> String.format("%.4f", tune.kP),
                        () -> change(() -> tune.kP += STEPS[step]),
                        () -> change(() -> tune.kP = Math.max(0, tune.kP - STEPS[step])))
            .add("kI", () -> String.format("%.4f", tune.kI),
                        () -> change(() -> tune.kI += STEPS[step]),
                        () -> change(() -> tune.kI = Math.max(0, tune.kI - STEPS[step])))
            .add("kD", () -> String.format("%.4f", tune.kD),
                        () -> change(() -> tune.kD += STEPS[step]),
                        () -> change(() -> tune.kD = Math.max(0, tune.kD - STEPS[step])))
            .add("kF (+/-0.01, 1.00 = as tuned)", () -> String.format("%.2f", tune.kF),
                        () -> change(() -> tune.kF += 0.01),
                        () -> change(() -> tune.kF = Math.max(0, tune.kF - 0.01)))
            .add("Starting RPM trim (+/-25)", () -> String.format("%+.0f", tune.trim),
                        () -> change(() -> tune.trim += 25),
                        () -> change(() -> tune.trim -= 25))
            .add("Target (for LB aim)", () -> TARGET_NAMES[target],
                        () -> { target = (target + 1) % TARGET_NAMES.length; applyTarget(); },
                        () -> { target = (target + TARGET_NAMES.length - 1) % TARGET_NAMES.length; applyTarget(); })
            .add("Indexer speed", () -> String.format("%.0f%%", indexer.getSpeedPercent()),
                        () -> indexer.adjustSpeed(RobotConfig.INDEX_SPEED_STEP),
                        () -> indexer.adjustSpeed(-RobotConfig.INDEX_SPEED_STEP));
    }

    private void change(Runnable edit) {
        edit.run();
        tune.save();
        startSpinUpTimer();
    }

    @Override
    public void init_loop() {
        menu.update(gamepad1);
        telemetry.addLine("TUNE " + piece + " SHOOTER: PIDF + starting RPM trim. Every change is saved and");
        telemetry.addLine("MainTeleOp uses it next time. Pick the Target, then PLAY.");
        telemetry.addData("Values from", tune.source());
        menu.show(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        menu.update(gamepad1);
        vision.update();
        targeting.update();

        if (gamepad1.options && gamepad1.shareWasPressed()) {
            tune.resetToCode();
            startSpinUpTimer();
        }

        boolean aimWanted = gamepad1.left_bumper;
        double yawRad = aimWanted ? drive.getYawRad() : 0;
        String pinpointStatus = aimWanted ? drive.getPinpointStatus() : "";
        double lockTurn = aimLock.update(aimWanted, targeting.hasTarget(), targeting.getAimErrorDeg(),
                targeting.getAimTurn(), yawRad, pinpointStatus.equals("READY"));
        if (aimLock.isLocked()) {
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, lockTurn);
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

        if (gamepad1.triangleWasPressed()) clearShots();
        if (gamepad1.crossWasPressed()) {
            if (shooter.isSpinning()) {
                shooter.stop();
            } else {
                shooter.spinUp();
                startSpinUpTimer();
            }
        }

        double baseRpm = baseRpm();
        shooter.setGains(tune.gains());
        shooter.setTargetRpm(baseRpm + tune.trim);
        shooter.update();

        if (gamepad1.right_bumper) indexer.feed();
        else if (gamepad1.circle) indexer.negfeed();
        else indexer.stop();

        if (gamepad1.right_trigger > 0.1) intake.in();
        else if (gamepad1.left_trigger > 0.1) intake.reverse();
        else intake.stop();

        measure();

        telemetry.addData("TUNING", "%s   values from %s", piece, tune.source());
        telemetry.addData("Flywheel", shooter.isSpinning()
                ? (shooter.atSpeed() ? ">>> AT SPEED - SHOOT (RB) <<<" : "spinning up...") : "OFF (CROSS to start)");
        telemetry.addData("Target RPM", "%.0f = %s %.0f %+.0f trim", shooter.getTargetRpm(),
                pollen() ? "POLLEN fixed" : (targeting.hasDistance() ? "NECTAR map" : "NECTAR no tag yet"),
                baseRpm, tune.trim);
        if (!pollen() && targeting.hasDistance()) {
            telemetry.addData("Distance", "%.1f in%s", targeting.getDistanceIn(), targeting.hasTarget() ? "" : " (last seen)");
        }
        telemetry.addData("Left  RPM / power", "%.0f / %.3f", shooter.getLeftRpm(), shooter.getLeftPower());
        telemetry.addData("Right RPM / power", "%.0f / %.3f", shooter.getRightRpm(), shooter.getRightPower());
        telemetry.addData("Steady error L / R", "%+.0f / %+.0f   (want within +/-30)", avgErrLeft, avgErrRight);
        telemetry.addData("Spin-up time", "%.0f ms", spinUpMs);
        telemetry.addData("Shots seen", "%d   (TRIANGLE clears)", shots);
        telemetry.addData("Last shot", "dropped to %.0f RPM, back in %.0f ms", dipLowest, recoveryMs);
        telemetry.addData("Worst recovery", "%.0f ms   (want under ~300)", worstRecoveryMs);
        if (aimLock.isLocked()) {
            telemetry.addData("AIM", "LOCKED  error %+.1f deg %s", aimLock.getErrorDeg(),
                    Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED" : "");
        } else {
            telemetry.addData("AIM", targeting.hasTarget() ? "tags seen (hold LB to lock)" : "no tags");
        }
        telemetry.addData("Battery", "%.2f V", shooter.getVolts());
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.addLine();
        telemetry.addLine("Saved (MainTeleOp uses these): " + tune.summary());
        telemetry.addLine("Hold OPTIONS + press SHARE = forget saved, back to RobotConfig");
        telemetry.update();
    }

    private double baseRpm() {
        if (pollen()) return RobotConfig.POLLEN_TELEOP_RPM;
        return DistanceRpm.rpmOr(targeting, RobotConfig.NECTAR_NO_TAG_RPM, false);
    }

    private void startSpinUpTimer() {
        spinUpTimer.reset();
        waitingForSpeed = true;
        inDip = false;
    }

    private void clearShots() {
        shots = 0;
        recoveryMs = 0;
        dipLowest = 0;
        worstRecoveryMs = 0;
    }

    private void applyTarget() {
        vision.setAlliance(TARGET_ALLIANCE[target]);
        vision.setFixedCell(TARGET_CELL[target]);
    }

    private void measure() {
        if (!shooter.isSpinning()) return;
        double target = shooter.getTargetRpm();
        double slowest = Math.min(shooter.getLeftRpm(), shooter.getRightRpm());
        boolean reached = slowest >= target - RobotConfig.SHOOTER_RPM_TOLERANCE;

        if (!waitingForSpeed && !inDip && calmTimer.seconds() > 1.0) {
            avgErrLeft = 0.95 * avgErrLeft + 0.05 * (shooter.getLeftRpm() - target);
            avgErrRight = 0.95 * avgErrRight + 0.05 * (shooter.getRightRpm() - target);
        }
        if (waitingForSpeed && reached) {
            spinUpMs = spinUpTimer.milliseconds();
            waitingForSpeed = false;
            calmTimer.reset();
        }
        double dipLine = target - 3 * RobotConfig.SHOOTER_RPM_TOLERANCE;
        if (!waitingForSpeed && !inDip && slowest < dipLine) {
            inDip = true;
            dipTimer.reset();
            lowestThisDip = slowest;
        }
        if (inDip) {
            lowestThisDip = Math.min(lowestThisDip, slowest);
            if (reached) {
                inDip = false;
                calmTimer.reset();
                shots++;
                recoveryMs = dipTimer.milliseconds();
                dipLowest = lowestThisDip;
                worstRecoveryMs = Math.max(worstRecoveryMs, recoveryMs);
            }
        }
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        indexer.stop();
        shooter.stop();
    }
}
