package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarSubsystem;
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
    private enum AimMode { TOGGLE_SQUARE, ALWAYS, OFF }

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private NectarSubsystem nectar;
    private RampSubsystem ramp;
    private RevServoSubsystem revServo;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private final AimLock aimLock = new AimLock();
    private final DriverMenu menu = new DriverMenu();

    private ShooterTune nectarTune, pollenTune, tune;
    private double nectarIndexerPct = RobotConfig.NECTAR_INDEXER_PERCENT;
    private double pollenIndexerPct = RobotConfig.POLLEN_INDEXER_PERCENT;

    private AimMode aimMode = AimMode.TOGGLE_SQUARE;
    private boolean aimOn = false, aimPaused = false, aimWanted = false;
    private boolean manual = false;
    private boolean feeding = false, nectarButtonHeld = false;
    private final ElapsedTime fastTurnTimer = new ElapsedTime();
    private final ElapsedTime feedWaitTimer = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        intake = new IntakeSubsystem(hardwareMap);
        intake.setSpeed(RobotConfig.INTAKE_TELEOP_PERCENT);
        indexer = new IndexerSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        nectar = new NectarSubsystem(hardwareMap);
        ramp = new RampSubsystem(hardwareMap);
        revServo = new RevServoSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        nectarTune = ShooterTune.load(ShooterTune.Piece.NECTAR);
        pollenTune = ShooterTune.load(ShooterTune.Piece.POLLEN);
        tune = pollenTune;
        addMenu();
    } 

    private void addMenu() {
        double max = RobotConfig.SHOOTER_MAX_RPM;
        menu.add("Shoot mode", () -> manual ? "MANUAL" : "AUTO", this::toggleManual, this::toggleManual)
            .add("Target", () -> vision.getTarget().label,
                        () -> vision.changeTarget(1),
                        () -> vision.changeTarget(-1))
            .add("Auto-aim", () -> aimMode.name().replace('_', ' '),
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 1) % 3],
                        () -> aimMode = AimMode.values()[(aimMode.ordinal() + 2) % 3])
            .number("RPM trim NECTAR", "%+.0f", () -> nectarTune.trim, v -> nectarTune.trim = v,
                        RobotConfig.SHOOTER_RPM_STEP, -max, max)
            .number("RPM trim POLLEN", "%+.0f", () -> pollenTune.trim, v -> pollenTune.trim = v,
                        RobotConfig.SHOOTER_RPM_STEP, -max, max)
            .number("Indexer NECTAR", "%.0f%%", () -> nectarIndexerPct, v -> nectarIndexerPct = v,
                        RobotConfig.INDEX_SPEED_STEP, 0, 100)
            .number("Indexer POLLEN", "%.0f%%", () -> pollenIndexerPct, v -> pollenIndexerPct = v,
                        RobotConfig.INDEX_SPEED_STEP, 0, 100)
            .number("Intake speed", "%.0f%%", intake::getSpeedPercent, intake::setSpeed,
                        RobotConfig.DRIVE_PERCENT_STEP, 0, 100)
            .number("Drive speed", "%.0f%%", drive::getSpeedPercent, drive::setSpeed,
                        RobotConfig.DRIVE_PERCENT_STEP, 10, 100)
            .number("Turn speed", "%.0f%%", drive::getTurnPercent, drive::setTurnSpeed,
                        RobotConfig.DRIVE_PERCENT_STEP, 10, 100)
            .add("Heading hold", () -> drive.isHeadingHold() ? "ON" : "OFF",
                        () -> drive.setHeadingHold(!drive.isHeadingHold()),
                        () -> drive.setHeadingHold(!drive.isHeadingHold()))
            .add("Drive mode", () -> drive.isFieldCentric() ? "FIELD-centric" : "ROBOT-centric",
                        this::toggleDriveMode,
                        this::toggleDriveMode)
            .number("Aim offset (deg)", "%+.1f", () -> RobotConfig.AIM_OFFSET_DEG, v -> RobotConfig.AIM_OFFSET_DEG = v,
                        RobotConfig.AIM_OFFSET_STEP_DEG, -90, 90);
    }

    private void toggleManual() {
        manual = !manual;
        nectar.forget();
    }

    private void toggleDriveMode() {
        drive.setFieldCentric(!drive.isFieldCentric());
        drive.resetHeading();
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
        ramp.hold();
        revServo.hold();
        gamepad1.resetEdgeDetection();
        gamepad2.resetEdgeDetection();
    }

    @Override
    public void loop() {
        menu.update(gamepad1);
        menu.update(gamepad2);
        vision.update();
        targeting.update();

        if (gamepad1.optionsWasPressed() | gamepad2.optionsWasPressed()) drive.resetHeading();
        if (gamepad1.triangleWasPressed() | gamepad2.triangleWasPressed()) ramp.toggle();
        if (gamepad1.shareWasPressed() | gamepad2.shareWasPressed()) revServo.toggle();

        driveAndAim();
        shootAndIntake();
        show();
    }

    private void driveAndAim() {
        if (gamepad1.squareWasPressed() | gamepad2.squareWasPressed()) {
            if (aimMode == AimMode.ALWAYS) aimPaused = !aimPaused;
            else aimOn = !aimOn;
        }
        if (aimMode == AimMode.OFF) aimOn = false;
        aimWanted = aimMode == AimMode.ALWAYS ? !aimPaused : aimOn;
        double lockTurn = aimLock.update(aimWanted, targeting, drive);

        double x = -stronger(gamepad1.left_stick_y, gamepad2.left_stick_y);
        double y = -stronger(gamepad1.left_stick_x, gamepad2.left_stick_x);
        if (aimLock.isLocked()) drive.driveWithTurn(x, y, lockTurn);
        else drive.drive(x, y, stronger(gamepad1.right_stick_x, gamepad2.right_stick_x));
    }

    private void shootAndIntake() {
        boolean reverseAll = pressed(gamepad1.left_trigger) || pressed(gamepad2.left_trigger);
        boolean intakeIn = pressed(gamepad1.right_trigger) || pressed(gamepad2.right_trigger);
        boolean nectarButton = gamepad1.left_bumper || gamepad2.left_bumper;
        boolean shooterButton = gamepad1.rightBumperWasPressed() | gamepad2.rightBumperWasPressed();

        boolean nectarSeen = !manual && nectar.update(shooter, indexer.getTravel(), feeding);
        if (nectarSeen || nectarButton && !nectarButtonHeld) revServo.openForNectar();
        nectarButtonHeld = nectarButton;
        tune = nectarButton || nectar.isNext() ? nectarTune : pollenTune;
        shooter.setGains(tune.gains);
        shooter.setShotDrop(manual ? 0 : tune.shotDrop);
        shooter.setTargetRpm(tune.rpm());
        indexer.setSpeed(tune == nectarTune ? nectarIndexerPct : pollenIndexerPct);

        if (reverseAll) {
            shooter.setRawPower(RobotConfig.SHOOTER_REVERSE_POWER);
        } else {
            if (shooterButton && !shooter.isSpinning()) shooter.spinUp();
            else if (shooterButton || !shooter.isSpinning()) shooter.stop();
            shooter.update();
        }

        boolean feedHeld = !reverseAll && (gamepad1.cross || gamepad2.cross);
        if (!feedHeld || feeding) feedWaitTimer.reset();
        if (feedWaitTimer.seconds() >= RobotConfig.FEED_ANYWAY_S) shooter.skipWait();
        feeding = feedHeld && (manual || !shooter.isSpinning() || shooter.readyToFeed() && revServo.isReady());
        revServo.update(nectarButton || nectar.isInside());

        if (reverseAll) indexer.negfeed();
        else if (feeding) indexer.feed();
        else if (gamepad1.circle || gamepad2.circle) indexer.negfeed();
        else indexer.stop();

        if (drive.getTurnRateDegPerSec() > RobotConfig.INTAKE_SPIN_DEG_PER_S) fastTurnTimer.reset();
        boolean turningFast = fastTurnTimer.seconds() < RobotConfig.INTAKE_SPIN_LINGER_S;
        if (reverseAll) intake.reverse();
        else if (intakeIn || turningFast || (feeding && shooter.isSpinning() && !indexer.isJammed())) intake.in();
        else intake.stop();

        if (indexer.consumeJamEvent()) {
            gamepad1.rumbleBlips(3);
            gamepad2.rumbleBlips(3);
        }
    }

    private void show() {
        telemetry.addData(manual ? "MANUAL " + tune.piece : tune.piece.name(), !shooter.isSpinning() ? "wheels off"
                : feeding ? "SHOOTING"
                : shooter.readyToFeed() && revServo.isReady() ? "READY" : "wait");
        telemetry.addData("RPM", "%.0f   L %.0f   R %.0f", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm());
        if (aimWanted) telemetry.addData("Aim", !aimLock.isLocked() ? "no tag"
                : Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED"
                : String.format("%+.1f deg", aimLock.getErrorDeg()));
        if (shooter.getVolts() < RobotConfig.LOW_BATTERY_VOLTS) {
            telemetry.addData("LOW BATTERY", "%.1f V", shooter.getVolts());
        }
        if (indexer.isJammed()) telemetry.addLine("INDEXER JAMMED");
        menu.show(telemetry);
        telemetry.update();
    }

    private static boolean pressed(double trigger) {
        return trigger > RobotConfig.TRIGGER_THRESHOLD;
    }

    private static double stronger(double a, double b) {
        return Math.abs(a) >= Math.abs(b) ? a : b;
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        indexer.stop();
        shooter.stop();
    }
}
