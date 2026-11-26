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
    private boolean wasAtSpeed = false;
    private final ElapsedTime spinTimer = new ElapsedTime();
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
        drive.setFieldCentric(false); // robot-centric by default
        drive.setHeadingHold(true); // rotational PID on by default
        intake = new IntakeSubsystem(hardwareMap);
        indexer = new IndexerSubsystem(hardwareMap);
        // Starting speeds (both start at 100%): indexer 90%, intake 98%
        indexer.adjustSpeed(90 - indexer.getSpeedPercent());
        intake.adjustSpeed(98 - intake.getSpeedPercent());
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
            .add("Shot spot (TRIANGLE)", this::spotName,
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
        // Both controllers have the same layout; either driver can do anything.
        menu.update(gamepad1);
        menu.update(gamepad2);
        vision.update();
        targeting.update();

        // OPTIONS = drive (heading) reset
        boolean reset1 = gamepad1.optionsWasPressed(), reset2 = gamepad2.optionsWasPressed();
        if (reset1 || reset2) drive.resetHeading();

        // SQUARE = centering toggle (in ALWAYS mode it pauses / resumes instead)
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

        // Sticks = drive: whichever controller is pushed harder wins on each axis
        double sx = -stronger(gamepad1.left_stick_y, gamepad2.left_stick_y); // minus: forward stick = forward
        double sy = -stronger(gamepad1.left_stick_x, gamepad2.left_stick_x);
        double turn = stronger(gamepad1.right_stick_x, gamepad2.right_stick_x);
        if (aimLock.isLocked()) {
            drive.driveWithTurn(sx, sy, lockTurn);
        } else {
            drive.drive(sx, sy, turn);
        }

        // LB (hold) = NECTAR shot RPMs, released = POLLEN
        pollen = !(gamepad1.left_bumper || gamepad2.left_bumper);
        boolean y1 = gamepad1.triangleWasPressed(), y2 = gamepad2.triangleWasPressed();
        if (y1 || y2) spot = (spot + 1) % 4;
        double baseRpm = spotRpm();
        if (aimWanted) baseRpm = DistanceRpm.rpmOr(targeting, baseRpm, pollen);
        shooter.setTargetRpm(baseRpm + rpmTrim);

        boolean outtakeAll = gamepad1.left_trigger > TRIGGER_THRESHOLD || gamepad2.left_trigger > TRIGGER_THRESHOLD;

        // RB = shooter sequence: spin up, run the intake once at speed (until RB released); indexer stays manual on CROSS
        // LT (reverse all) wins over RB: shooter runs backwards with the intake and indexer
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

        // Shake both controllers the moment the shooter reaches speed (RB held)
        boolean upToSpeed = shooting && shooter.atSpeed();
        if (upToSpeed && !wasAtSpeed) {
            gamepad1.rumble(400);
            gamepad2.rumble(400);
        }
        wasAtSpeed = upToSpeed;

        boolean intakeIn = gamepad1.right_trigger > TRIGGER_THRESHOLD || gamepad2.right_trigger > TRIGGER_THRESHOLD;
        boolean indexFwd = gamepad1.cross || gamepad2.cross;
        boolean indexBack = gamepad1.circle || gamepad2.circle;

        // Robot spinning fast -> run the intake (keeps going briefly after the spin slows)
        double turnRate = drive.getTurnRateDegPerSec();
        if (turnRate > RobotConfig.INTAKE_SPIN_DEG_PER_S) spinTimer.reset();
        boolean spinIntake = spinTimer.seconds() < RobotConfig.INTAKE_SPIN_LINGER_S;

        // Intake: LT = reverse (outtake everything), RB = runs with the shooter feed, RT = in, fast spin = in
        if (outtakeAll) intake.reverse();
        else if (intakeIn || (shooting && shotFeeding) || spinIntake) intake.in();
        else intake.stop();

        // Indexer is manual: LT = reverse, CROSS = index, CIRCLE = index backwards
        if (outtakeAll) indexer.negfeed();
        else if (indexFwd) indexer.feed();
        else if (indexBack) indexer.negfeed();
        else indexer.stop();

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
            telemetry.addData("Distance (in)", "%.1f%s   %s map RPM %s", targeting.getDistanceIn(),
                    targeting.hasTarget() ? "" : " (last seen)", pollen ? "POLLEN" : "NECTAR",
                    DistanceRpm.hasMap(pollen)
                            ? String.format("%.0f", DistanceRpm.rpmFor(targeting.getDistanceIn(), pollen))
                            : "(none yet - using spot RPM)");
        }
        telemetry.addData("SHOT", "%s  %s%s", pollen ? "POLLEN" : "NECTAR", spotName(),
                shooting ? (shotFeeding ? "   FIRING" : "   spinning up") : "");
        telemetry.addData("Shooter RPM", "target %.0f   L %.0f / R %.0f   %s", shooter.getTargetRpm(),
                shooter.getLeftRpm(), shooter.getRightRpm(), shooter.atSpeed() ? "AT SPEED" : "");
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
