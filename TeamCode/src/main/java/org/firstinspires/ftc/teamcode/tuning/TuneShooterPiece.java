package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.NectarSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.AimLock;
import org.firstinspires.ftc.teamcode.util.DriverMenu;

import java.text.DecimalFormat;
import java.util.function.DoubleConsumer;
import java.util.function.DoubleSupplier;

public abstract class TuneShooterPiece extends OpMode {
    private static final DecimalFormat GAIN = new DecimalFormat("0.0###");

    private final ShooterTune.Piece piece;
    private ShooterTune tune;

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;
    private NectarSubsystem nectar;
    private ShotDropMeter shotDrop;
    private final DriverMenu menu = new DriverMenu();
    private final AimLock aimLock = new AimLock();
    private int step = 1;

    private FtcDashboard dashboard;

    protected TuneShooterPiece(ShooterTune.Piece piece) {
        this.piece = piece;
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
        indexer.setSpeed(piece.indexerPercent());
        shooter = new ShooterSubsystem(hardwareMap);
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        tune = ShooterTune.load(piece);
        shooter.setGains(tune.gains);
        dashboard = FtcDashboard.getInstance();
        if (!pullFromDashboard()) pushToDashboard();

        menu.add("Step size", () -> String.format("%.1f", stepSize()),
                () -> step = Math.min(step + 1, RobotConfig.TUNER_GAIN_STEPS.length - 1),
                () -> step = Math.max(step - 1, 0));
        addPidf("LEFT ", tune.left);
        addPidf("RIGHT", tune.right);
        menu.add("Starting RPM trim", () -> String.format("%+.0f", tune.trim),
                        () -> change(() -> tune.trim += RobotConfig.TUNER_TRIM_STEP),
                        () -> change(() -> tune.trim -= RobotConfig.TUNER_TRIM_STEP))
            .add("Target (for LB aim)", () -> vision.getTarget().label,
                        () -> vision.changeTarget(1),
                        () -> vision.changeTarget(-1))
            .number("Indexer speed", "%.0f%%", indexer::getSpeedPercent, indexer::setSpeed,
                        RobotConfig.INDEX_SPEED_STEP, 0, 100);
        shotDrop = new ShotDropMeter(tune);
        menu.add("Measure shot drop", shotDrop::status, shotDrop::start, shotDrop::clear);
        if (piece == ShooterTune.Piece.NECTAR) {
            nectar = new NectarSubsystem(hardwareMap);
            menu.add("Measure NECTAR path",
                        () -> tune.shotDrop > 0 ? nectar.measureStatus() : "do shot drop first",
                        () -> { if (tune.shotDrop > 0) nectar.startMeasuring(); },
                        nectar::stopMeasuring);
        }
    }

    private void addPidf(String side, ShooterSubsystem.Pidf g) {
        addGain(side + " P", () -> g.kP, v -> g.kP = v);
        addGain(side + " I", () -> g.kI, v -> g.kI = v);
        addGain(side + " D", () -> g.kD, v -> g.kD = v);
        addGain(side + " F", () -> g.kF, v -> g.kF = v);
    }

    private void addGain(String name, DoubleSupplier get, DoubleConsumer set) {
        menu.add(name, () -> GAIN.format(get.getAsDouble()),
                () -> change(() -> set.accept(get.getAsDouble() + stepSize())),
                () -> change(() -> set.accept(Math.max(0, get.getAsDouble() - stepSize()))));
    }

    private double stepSize() {
        return RobotConfig.TUNER_GAIN_STEPS[step];
    }

    private void change(Runnable edit) {
        edit.run();
        tune.save();
        pushToDashboard();
    }

    private void pushToDashboard() {
        ShooterDashboard.push(tune);
        if (dashboard != null) dashboard.updateConfig();
    }

    private boolean pullFromDashboard() {
        if (!ShooterDashboard.pull(tune)) return false;
        if (dashboard != null) dashboard.updateConfig();
        return true;
    }

    private void sendGraph() {
        if (dashboard == null) return;
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("target RPM", shooter.getTargetRpm());
        packet.put("left RPM", shooter.getLeftRpm());
        packet.put("right RPM", shooter.getRightRpm());
        dashboard.sendTelemetryPacket(packet);
    }

    private void show() {
        telemetry.addData("Target RPM", "%.0f", shooter.getTargetRpm());
        telemetry.addData("Current RPM", "L %.0f   R %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
        telemetry.addLine();
        menu.show(telemetry);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        menu.update(gamepad1);
        pullFromDashboard();
        shooter.setTargetRpm(tune.rpm());
        show();
    }

    @Override
    public void loop() {
        menu.update(gamepad1);
        pullFromDashboard();
        vision.update();
        targeting.update();

        if (gamepad1.options && gamepad1.shareWasPressed()) {
            tune.resetToCode();
            pushToDashboard();
        }

        double lockTurn = aimLock.update(gamepad1.left_bumper, targeting, drive);
        if (aimLock.isLocked()) {
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, lockTurn);
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

        if (gamepad1.crossWasPressed()) {
            if (shooter.isSpinning()) shooter.stop();
            else shooter.spinUp();
        }

        shooter.setTargetRpm(tune.rpm());
        shooter.setShotDrop(tune.shotDrop);
        shooter.update();

        boolean feeding = gamepad1.right_bumper;
        boolean measuring = shotDrop.isMeasuring() || nectar != null && nectar.isMeasuring();
        if (nectar != null && nectar.isMeasuring()) {
            feeding = feeding && shooter.readyToFeed() && !shooter.isRecovering();
            nectar.update(shooter, indexer.getTravel(), feeding);
        }

        if (shotDrop.isMeasuring()) {
            feeding = feeding && shooter.readyToFeed();
            shotDrop.update(shooter, feeding);
        }
        if (measuring) intake.setSpeed(RobotConfig.INTAKE_TELEOP_PERCENT);

        if (feeding) indexer.feed();
        else if (gamepad1.circle) indexer.negfeed();
        else indexer.stop();

        if (gamepad1.right_trigger > RobotConfig.TRIGGER_THRESHOLD || measuring && feeding) intake.in();
        else if (gamepad1.left_trigger > RobotConfig.TRIGGER_THRESHOLD) intake.reverse();
        else intake.stop();

        sendGraph();
        show();
    }

    @Override
    public void stop() {
        drive.stop();
        intake.stop();
        indexer.stop();
        shooter.stop();
    }
}
