package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.AimLock;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

@TeleOp(name = "Tune 2: Shooter PIDF (3 spots)", group = "Tuning")
public class Tune2ShooterPIDF extends OpMode {
    private static final String[] TARGET_NAMES = {
            "RED auto (upward CELL)", "BLUE auto (upward CELL)",
            "RED SCORING 30-33", "RED AUDIENCE 34-37", "BLUE SCORING 42-45", "BLUE AUDIENCE 38-41"};
    private static final VisionSubsystem.Alliance[] TARGET_ALLIANCE = {
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.BLUE,
            VisionSubsystem.Alliance.RED, VisionSubsystem.Alliance.RED,
            VisionSubsystem.Alliance.BLUE, VisionSubsystem.Alliance.BLUE};
    private static final int[] TARGET_CELL = {-1, -1, 0, 1, 3, 2};

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final DriverMenu menu = new DriverMenu();
    private final AimLock aimLock = new AimLock();

    private boolean pollen = false;
    private int spot = 0;
    private int target = 0;

    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime dipTimer = new ElapsedTime();
    private final ElapsedTime calmTimer = new ElapsedTime();
    private boolean waitingForSpeed = false, inDip = false;
    private double spinUpMs = 0, recoveryMs = 0, dipLowest = 0, lowestThisDip = 0;
    private double avgErrLeft = 0, avgErrRight = 0;
    private int shots = 0;
    private double worstRecoveryMs = 0;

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

        menu.add("Piece", () -> pollen ? "POLLEN" : "NECTAR",
                        () -> { pollen = !pollen; clearShots(); },
                        () -> { pollen = !pollen; clearShots(); })
            .add("Spot", () -> RobotConfig.SPOT_NAMES[spot],
                        () -> nextSpot(1),
                        () -> nextSpot(-1))
            .add("Spot RPM (+/-25)", () -> String.format("%.0f", spotRpms()[spot]),
                        () -> changeSpotRpm(25),
                        () -> changeSpotRpm(-25))
            .add("kP (+/-0.0001)", () -> String.format("%.5f", RobotConfig.SHOOTER_KP),
                        () -> RobotConfig.SHOOTER_KP += 0.0001,
                        () -> RobotConfig.SHOOTER_KP = Math.max(0, RobotConfig.SHOOTER_KP - 0.0001))
            .add("kI (+/-0.0001)", () -> String.format("%.5f", RobotConfig.SHOOTER_KI),
                        () -> RobotConfig.SHOOTER_KI += 0.0001,
                        () -> RobotConfig.SHOOTER_KI = Math.max(0, RobotConfig.SHOOTER_KI - 0.0001))
            .add("Left kV (+/-0.000002)", () -> String.format("%.7f", RobotConfig.SHOOTER_LEFT_KV),
                        () -> RobotConfig.SHOOTER_LEFT_KV += 0.000002,
                        () -> RobotConfig.SHOOTER_LEFT_KV = Math.max(0, RobotConfig.SHOOTER_LEFT_KV - 0.000002))
            .add("Right kV (+/-0.000002)", () -> String.format("%.7f", RobotConfig.SHOOTER_RIGHT_KV),
                        () -> RobotConfig.SHOOTER_RIGHT_KV += 0.000002,
                        () -> RobotConfig.SHOOTER_RIGHT_KV = Math.max(0, RobotConfig.SHOOTER_RIGHT_KV - 0.000002))
            .add("Target (for LB aim)", () -> TARGET_NAMES[target],
                        () -> { target = (target + 1) % TARGET_NAMES.length; applyTarget(); },
                        () -> { target = (target + TARGET_NAMES.length - 1) % TARGET_NAMES.length; applyTarget(); })
            .add("Indexer speed", () -> String.format("%.0f%%", indexer.getSpeedPercent()),
                        () -> indexer.adjustSpeed(RobotConfig.INDEX_SPEED_STEP),
                        () -> indexer.adjustSpeed(-RobotConfig.INDEX_SPEED_STEP));
    }

    @Override
    public void init_loop() {
        menu.update(gamepad1);
        telemetry.addLine("TUNE 2: Shooter PIDF at 3 spots. Pick Piece + Target, then PLAY.");
        menu.show(telemetry);
        telemetry.update();
    }

    @Override
    public void loop() {
        menu.update(gamepad1);
        vision.update();
        targeting.update();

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

        if (gamepad1.xWasPressed()) nextSpot(1);
        if (gamepad1.yWasPressed()) clearShots();
        if (gamepad1.aWasPressed()) {
            if (shooter.isSpinning()) {
                shooter.stop();
            } else {
                shooter.spinUp();
                startSpinUpTimer();
            }
        }

        shooter.setTargetRpm(spotRpms()[spot]);
        shooter.update();

        if (gamepad1.right_bumper) indexer.feed();
        else if (gamepad1.b) indexer.negfeed();
        else indexer.stop();

        if (gamepad1.right_trigger > 0.1) intake.in();
        else if (gamepad1.left_trigger > 0.1) intake.reverse();
        else intake.stop();

        measure();

        double target = shooter.getTargetRpm();
        telemetry.addData("TUNING", "%s at %s", pollen ? "POLLEN" : "NECTAR", RobotConfig.SPOT_NAMES[spot]);
        telemetry.addData("Flywheel", shooter.isSpinning()
                ? (shooter.atSpeed() ? ">>> AT SPEED - SHOOT (RB) <<<" : "spinning up...") : "OFF (A to start)");
        telemetry.addData("Target RPM", "%.0f", target);
        telemetry.addData("Left  RPM / power", "%.0f / %.3f", shooter.getLeftRpm(), shooter.getLeftPower());
        telemetry.addData("Right RPM / power", "%.0f / %.3f", shooter.getRightRpm(), shooter.getRightPower());
        telemetry.addData("Steady error L / R", "%+.0f / %+.0f   (want within +/-30)", avgErrLeft, avgErrRight);
        telemetry.addData("Spin-up time", "%.0f ms", spinUpMs);
        telemetry.addData("Shots seen", "%d   (Y clears)", shots);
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
        telemetry.addLine("--- COPY INTO RobotConfig.java ---");
        telemetry.addLine(String.format("public static double[] NECTAR_SPOT_RPMS = {%.0f, %.0f, %.0f};",
                RobotConfig.NECTAR_SPOT_RPMS[0], RobotConfig.NECTAR_SPOT_RPMS[1], RobotConfig.NECTAR_SPOT_RPMS[2]));
        telemetry.addLine(String.format("public static double[] POLLEN_SPOT_RPMS = {%.0f, %.0f, %.0f};",
                RobotConfig.POLLEN_SPOT_RPMS[0], RobotConfig.POLLEN_SPOT_RPMS[1], RobotConfig.POLLEN_SPOT_RPMS[2]));
        telemetry.addLine(String.format("SHOOTER_KP = %.5f;  SHOOTER_KI = %.5f;", RobotConfig.SHOOTER_KP, RobotConfig.SHOOTER_KI));
        telemetry.addLine(String.format("SHOOTER_LEFT_KV = %.7f;  SHOOTER_RIGHT_KV = %.7f;",
                RobotConfig.SHOOTER_LEFT_KV, RobotConfig.SHOOTER_RIGHT_KV));
        telemetry.update();
    }

    private double[] spotRpms() {
        return pollen ? RobotConfig.POLLEN_SPOT_RPMS : RobotConfig.NECTAR_SPOT_RPMS;
    }

    private void changeSpotRpm(double delta) {
        double[] rpms = spotRpms();
        rpms[spot] = Range.clip(rpms[spot] + delta, 0, RobotConfig.SHOOTER_MAX_RPM);
        startSpinUpTimer();
    }

    private void nextSpot(int dir) {
        spot = (spot + RobotConfig.SPOT_NAMES.length + dir) % RobotConfig.SPOT_NAMES.length;
        clearShots();
        startSpinUpTimer();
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

        double reachLine = target - RobotConfig.SHOOTER_RPM_TOLERANCE;
        boolean reached = slowest >= reachLine;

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
