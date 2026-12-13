package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerColorSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RevServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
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

    private enum AimMode { TOGGLE_SQUARE, ALWAYS, OFF }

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
    private AimMode aimMode = AimMode.TOGGLE_SQUARE;
    private boolean centering = false;
    private boolean shotFeeding = false;
    private final ElapsedTime spinTimer = new ElapsedTime();
    private boolean pollen = false;
    private IndexerColorSubsystem color;
    private IndexerColorSubsystem upColor;
    private RampSubsystem ramp;
    private RevServoSubsystem revServo;
    private final ElapsedTime colorTimer = new ElapsedTime();
    private final ElapsedTime revOpenTimer = new ElapsedTime();
    private boolean revAutoOpen = false;
    private final ElapsedTime servoMoveTimer = new ElapsedTime();
    private boolean nectarHold = false;
    private final ElapsedTime holdSpinTimer = new ElapsedTime();
    private boolean colorForcesNectar = false;
    private int colorPieces = 0;
    private boolean shotArmed = false;
    private boolean shotRecovering = false;
    private double shotPeakRpm = 0, shotLowRpm = 0;
    private double lastShotDip = 0;
    private double biggestColorDrop = 0;
    private ShooterTune nectarTune, pollenTune;
    private double nectarIndexerPct = RobotConfig.NECTAR_INDEXER_PERCENT;
    private double pollenIndexerPct = RobotConfig.POLLEN_INDEXER_PERCENT;
    private double nectarTrim = 0;
    private double pollenTrim = 0;
    private final ElapsedTime loopTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        drive.setHeadingHold(true);
        intake = new IntakeSubsystem(hardwareMap);
        indexer = new IndexerSubsystem(hardwareMap);
        intake.adjustSpeed(98 - intake.getSpeedPercent());
        shooter = new ShooterSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        color = new IndexerColorSubsystem(hardwareMap);
        upColor = IndexerColorSubsystem.tryCreate(hardwareMap, RobotConfig.UP_COLOR);
        nectarTune = ShooterTune.load(ShooterTune.Piece.NECTAR);
        pollenTune = ShooterTune.load(ShooterTune.Piece.POLLEN);
        nectarTrim = nectarTune.trim;
        pollenTrim = pollenTune.trim;
        ramp = new RampSubsystem(hardwareMap);
        revServo = new RevServoSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        applyTarget();

        menu.add("Target", () -> TARGET_NAMES[target],
                        () -> { target = (target + 1) % TARGET_NAMES.length; applyTarget(); },
                        () -> { target = (target + TARGET_NAMES.length - 1) % TARGET_NAMES.length; applyTarget(); })
            .add("Auto-aim", () -> aimMode.name().replace('_', ' '),
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 1) % 3],
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 2) % 3])
            .add("RPM trim NECTAR", () -> String.format("%+.0f", nectarTrim),
                        () -> nectarTrim += RobotConfig.SHOOTER_RPM_STEP,
                        () -> nectarTrim -= RobotConfig.SHOOTER_RPM_STEP)
            .add("RPM trim POLLEN", () -> String.format("%+.0f", pollenTrim),
                        () -> pollenTrim += RobotConfig.SHOOTER_RPM_STEP,
                        () -> pollenTrim -= RobotConfig.SHOOTER_RPM_STEP)
            .add("Indexer NECTAR", () -> String.format("%.0f%%", nectarIndexerPct),
                        () -> nectarIndexerPct = Range.clip(nectarIndexerPct + RobotConfig.INDEX_SPEED_STEP, 0, 100),
                        () -> nectarIndexerPct = Range.clip(nectarIndexerPct - RobotConfig.INDEX_SPEED_STEP, 0, 100))
            .add("Indexer POLLEN", () -> String.format("%.0f%%", pollenIndexerPct),
                        () -> pollenIndexerPct = Range.clip(pollenIndexerPct + RobotConfig.INDEX_SPEED_STEP, 0, 100),
                        () -> pollenIndexerPct = Range.clip(pollenIndexerPct - RobotConfig.INDEX_SPEED_STEP, 0, 100))
            .add("Intake speed", () -> String.format("%.0f%%", intake.getSpeedPercent()),
                        () -> intake.adjustSpeed(10),
                        () -> intake.adjustSpeed(-10))
            .add("Drive speed", () -> String.format("%.0f%%", drive.getSpeedPercent()),
                        () -> drive.adjustSpeed(10),
                        () -> drive.adjustSpeed(-10))
            .add("Turn speed", () -> String.format("%.0f%%", drive.getTurnPercent()),
                        () -> drive.adjustTurnSpeed(10),
                        () -> drive.adjustTurnSpeed(-10))
            .add("Heading hold", () -> drive.isHeadingHold() ? "ON" : "OFF",
                        () -> drive.setHeadingHold(!drive.isHeadingHold()),
                        () -> drive.setHeadingHold(!drive.isHeadingHold()))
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
        menu.update(gamepad2);
        vision.update();
        targeting.update();

        boolean reset1 = gamepad1.optionsWasPressed(), reset2 = gamepad2.optionsWasPressed();
        if (reset1 || reset2) drive.resetHeading();

        if (gamepad1.triangleWasPressed() | gamepad2.triangleWasPressed()) ramp.toggle();

        if (gamepad1.shareWasPressed() | gamepad2.shareWasPressed()) {
            revServo.toggle();
            revAutoOpen = false;
        }

        boolean sq1 = gamepad1.squareWasPressed(), sq2 = gamepad2.squareWasPressed();
        if (sq1 || sq2) {
            if (aimMode == AimMode.ALWAYS) alwaysPaused = !alwaysPaused;
            else centering = !centering;
        }
        if (aimMode == AimMode.OFF) centering = false;
        boolean aimWanted = (aimMode == AimMode.ALWAYS && !alwaysPaused)
                || (aimMode == AimMode.TOGGLE_SQUARE && centering);
        double yawRad = aimWanted ? drive.getYawRad() : 0;
        String pinpointStatus = aimWanted ? drive.getPinpointStatus() : "";
        double lockTurn = aimLock.update(aimWanted, targeting.hasTarget(), targeting.getAimErrorDeg(),
                targeting.getAimTurn(), yawRad, pinpointStatus.equals("READY"));

        double sx = -stronger(gamepad1.left_stick_y, gamepad2.left_stick_y);
        double sy = -stronger(gamepad1.left_stick_x, gamepad2.left_stick_x);
        double turn = stronger(gamepad1.right_stick_x, gamepad2.right_stick_x);
        if (aimLock.isLocked()) {
            drive.driveWithTurn(sx, sy, lockTurn);
        } else {
            drive.drive(sx, sy, turn);
        }

        pollen = !(gamepad1.left_bumper || gamepad2.left_bumper);
        color.update();
        if (upColor != null) upColor.update();
        boolean newOnColor = color.consumeNewPiece();
        boolean newOnUp = upColor != null && upColor.consumeNewPiece();
        if (newOnColor || newOnUp) {
            if (RobotConfig.REV_SERVO_OPEN_ON_NECTAR) {
                revServo.open();
                revOpenTimer.reset();
                servoMoveTimer.reset();
                revAutoOpen = true;
            }
            if (RobotConfig.NECTAR_HOLD_INDEXER && !nectarHold) {
                nectarHold = true;
                holdSpinTimer.reset();
            }
            if (colorTimer.seconds() >= RobotConfig.COLOR_SAME_PIECE_S) {
                colorPieces = Math.min(colorPieces + 1, 3);
            }
        }
        if (revAutoOpen && !nectarHold && revOpenTimer.seconds() >= RobotConfig.REV_SERVO_NECTAR_OPEN_S) {
            revServo.close();
            revAutoOpen = false;
        }
        if (color.seesColor() || (upColor != null && upColor.seesColor())) colorTimer.reset();
        if (colorPieces > 0) {
            double rpm = Math.min(shooter.getLeftRpm(), shooter.getRightRpm());
            if (!shooter.isSpinning()) {
                shotArmed = false;
                shotRecovering = false;
            } else if (!shotArmed) {
                shotArmed = true;
                shotPeakRpm = rpm;
            } else if (shotRecovering) {
                shotLowRpm = Math.min(shotLowRpm, rpm);
                if (rpm > shotLowRpm + RobotConfig.COLOR_SHOT_DIP_RPM / 2) {
                    shotRecovering = false;
                    shotPeakRpm = rpm;
                }
            } else {
                shotPeakRpm = Math.max(shotPeakRpm, rpm);
                double drop = Math.min(shotPeakRpm, shooter.getTargetRpm()) - rpm;
                biggestColorDrop = Math.max(biggestColorDrop, drop);
                if (drop > RobotConfig.COLOR_SHOT_DIP_RPM) {
                    colorPieces--;
                    lastShotDip = shotPeakRpm - rpm;
                    shotRecovering = true;
                    shotLowRpm = rpm;
                }
            }
            if (colorPieces > 0 && colorTimer.seconds() > RobotConfig.COLOR_NECTAR_MAX_S) {
                colorPieces = 0;
            }
            if (colorPieces == 0) shotArmed = false;
        }
        colorForcesNectar = colorPieces > 0;
        if (colorForcesNectar) pollen = false;
        if (pollen) {
            shooter.setGains(pollenTune.gains());
        } else {
            shooter.setGains(nectarTune.gains());
        }
        double indexerPct = pollen ? pollenIndexerPct : nectarIndexerPct;
        indexer.adjustSpeed(indexerPct - indexer.getSpeedPercent());
        shooter.setTargetRpm(Range.clip(shotRpm() + trim(), 0, RobotConfig.SHOOTER_MAX_RPM));

        boolean outtakeAll = gamepad1.left_trigger > TRIGGER_THRESHOLD || gamepad2.left_trigger > TRIGGER_THRESHOLD;

        boolean shooting = gamepad1.right_bumper || gamepad2.right_bumper;
        if (outtakeAll) {
            shooter.setRawPower(RobotConfig.SHOOTER_REVERSE_POWER);
            shotFeeding = false;
        } else {
            if (shooting) {
                shooter.spinUp();
                if (shooter.atSpeed()) shotFeeding = true;
            } else {
                shooter.stop();
                shotFeeding = false;
            }
            shooter.update();
        }

        boolean intakeIn = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean indexFwd = gamepad1.cross || gamepad2.cross;
        boolean indexBack = gamepad1.circle || gamepad2.circle;

        double turnRate = drive.getTurnRateDegPerSec();
        if (turnRate > RobotConfig.INTAKE_SPIN_DEG_PER_S) spinTimer.reset();
        boolean spinIntake = spinTimer.seconds() < RobotConfig.INTAKE_SPIN_LINGER_S;

        if (outtakeAll) intake.reverse();
        else if (intakeIn || (shooting && shotFeeding) || spinIntake) intake.in();
        else intake.stop();

        if (nectarHold) {
            if (!shooter.isSpinning()) holdSpinTimer.reset();
            boolean servoReady = !revAutoOpen || !revServo.isConnected()
                    || servoMoveTimer.seconds() >= RobotConfig.REV_SERVO_MOVE_S;
            boolean rpmReady = shooter.atSpeed()
                    || (shooter.isSpinning() && holdSpinTimer.seconds() >= RobotConfig.NECTAR_HOLD_MAX_SPIN_S);
            if ((servoReady && rpmReady) || outtakeAll || colorPieces == 0) {
                nectarHold = false;
                revOpenTimer.reset();
            }
        }

        if (outtakeAll) indexer.negfeed();
        else if (indexFwd && !nectarHold) indexer.feed();
        else if (indexBack) indexer.negfeed();
        else indexer.stop();

        if (indexer.consumeJamEvent()) {
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
        }
        if (nectarHold) {
            telemetry.addData("INDEXER", ">>> NECTAR: stopped until %s <<<",
                    !shooter.isSpinning() ? "you hold RB (shooter at NECTAR RPM)"
                            : !shooter.atSpeed() ? "shooter at NECTAR RPM" : "servo is open");
        }
        if (indexer.isJammed()) {
            telemetry.addData("INDEXER", ">>> JAMMED - backing up, then trying again <<<");
        }

        boolean ready = aimWanted && targeting.isAimed() && shooter.atSpeed();
        telemetry.addData("READY TO SHOOT", ready ? ">>> YES <<<" : "no");
        if (vision.hasTarget()) {
            telemetry.addData("DETECTED", ">>> %s, %d tag%s <<<", vision.cellName(), vision.getTagCount(),
                    vision.getTagCount() == 1 ? "" : "s");
        } else {
            telemetry.addData("DETECTED", "no - no %s tags in view", TARGET_NAMES[target]);
            telemetry.addData("Limelight", vision.getRawStatus());
        }
        if (aimLock.isLocked()) {
            telemetry.addData("LOCKED", "%s   error %+.1f deg  %s",
                    vision.hasTarget() ? "on tags" : "holding heading (tags out of view)",
                    aimLock.getErrorDeg(),
                    Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED" : "");
        } else if (aimLock.gaveUp()) {
            telemetry.addData("LOCK", "hold STOPPED: turned away or Pinpoint not ready - check PINPOINT_HEADING_SIGN");
        } else if (aimMode == AimMode.ALWAYS && alwaysPaused) {
            telemetry.addData("LOCK", "paused (SQUARE to resume)");
        }
        if (aimWanted) {
            telemetry.addData("Pinpoint", "heading %.1f deg   %s  (turn LEFT = goes UP)",
                    Math.toDegrees(yawRad), pinpointStatus);
        }
        if (DistanceRpm.ENABLED && targeting.hasDistance()) {
            telemetry.addData("Distance (in)", "%.1f%s   %s", targeting.getDistanceIn(),
                    targeting.hasTarget() ? "" : " (last seen)",
                    pollen ? String.format("POLLEN: always %.0f RPM", RobotConfig.POLLEN_TELEOP_RPM)
                            : String.format("NECTAR map RPM %.0f", shotRpm()));
        }
        telemetry.addData("Color sensors", "%s %s   %s %s", RobotConfig.INDEXER_COLOR, seenName(color),
                RobotConfig.UP_COLOR, upColor == null ? "NOT IN CONFIG" : seenName(upColor));
        if (colorForcesNectar) {
            telemetry.addData("COLOR", ">>> %d colored piece%s -> NECTAR until shot (%s) <<<",
                    colorPieces, colorPieces == 1 ? "" : "s",
                    !shotArmed ? "hold RB to shoot" : shotRecovering ? "RPM coming back" : "watching RPM");
        }
        if (biggestColorDrop > 0) telemetry.addData("Color shot dips", "last counted %.0f, biggest seen %.0f (needs %.0f)",
                lastShotDip, biggestColorDrop, RobotConfig.COLOR_SHOT_DIP_RPM);
        telemetry.addData("SHOT", "%s%s%s", rpmName(),
                trim() != 0 ? String.format("  trim %+.0f", trim()) : "",
                shooting ? (shotFeeding ? "   FIRING" : "   spinning up") : "");
        ShooterTune t = pollen ? pollenTune : nectarTune;
        telemetry.addData("Shooter PIDF", "%s  P %.4f  I %.4f  D %.4f  F %.2f  (%s)", t.piece,
                t.kP, t.kI, t.kD, t.kF, t.source());
        telemetry.addData("Shooter RPM", "target %.0f   L %.0f / R %.0f   %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
        telemetry.addData("Ramp (TRIANGLE)", "%s   %s", ramp.status(), ramp.spotsSource());
        telemetry.addData("REV servo (SHARE)", "%s%s   %s", revServo.status(),
                revAutoOpen ? " (NECTAR: opened, closing)" : "", revServo.spotsSource());
        telemetry.addData("Turn rate", "%.0f deg/s%s", turnRate, spinIntake ? "   SPIN INTAKE" : "");
        telemetry.addData("Heading hold", !drive.isHeadingHold() ? "OFF"
                : drive.isHoldingHeading() ? String.format("LOCKED  corr %+.2f", drive.getHoldCorrection()) : "on");
        telemetry.addData("Battery (V)", "%.2f      Loop %.0f ms", shooter.getVolts(), loopTimer.milliseconds());
        loopTimer.reset();
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }

    private static double stronger(double a, double b) {
        return Math.abs(a) >= Math.abs(b) ? a : b;
    }

    private double trim() {
        return pollen ? pollenTrim : nectarTrim;
    }

    private static String seenName(IndexerColorSubsystem s) {
        return s.getSeen() == IndexerColorSubsystem.Seen.NOTHING ? "nothing" : s.getSeen().name();
    }

    private double shotRpm() {
        if (pollen) return RobotConfig.POLLEN_TELEOP_RPM;
        return DistanceRpm.rpmOr(targeting, RobotConfig.NECTAR_NO_TAG_RPM, false);
    }

    private String rpmName() {
        if (pollen) return "POLLEN = " + Math.round(RobotConfig.POLLEN_TELEOP_RPM) + " (fixed)";
        if (!targeting.hasDistance()) return "NECTAR = " + Math.round(shotRpm()) + " (no tag seen yet)";
        return "NECTAR map = " + Math.round(shotRpm());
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
