package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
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
import org.firstinspires.ftc.teamcode.util.ShotTable;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * One OpMode for the whole shooter:
 *  - build a distance -> RPM map for NECTAR and for POLLEN (about 10 spots each)
 *  - tune the flywheel PIDF (kS, kV, kP, kI, kD) with live spin-up / recovery numbers
 *  - OPTIONS shows a PHOTO screen with every value to copy into RobotConfig
 *
 * Gamepad 1:
 *   sticks = drive          LB (hold) = aim lock on the tags
 *   RB = flywheel on/off    CROSS (hold) = index      CIRCLE (hold) = index backwards
 *   RT = intake             LT = intake reverse
 *   TRIANGLE = SAVE point (Limelight distance + current RPM) for the current piece
 *   SQUARE = undo last point of the current piece
 *   OPTIONS = photo screen on/off       SHARE = reset the PIDF shot stats
 *   D-pad = settings menu (piece, RPM, RPM source, PIDF gains, target)
 */
@TeleOp(name = "Tune 6: Shot Map + PIDF", group = "Tuning")
public class Tune6ShotMapPIDF extends OpMode {
    private static final String FILE = "/sdcard/FIRST/shot_map.txt";
    private static final double REPLACE_WITHIN_IN = 3.0; // saving near an old point replaces it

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

    private final List<double[]> nectar = new ArrayList<>(); // {distance_in, rpm}
    private final List<double[]> pollen = new ArrayList<>();
    private boolean isPollen = false;
    private boolean useMap = false;  // RPM source: false = manual, true = from the map being built
    private double manualRpm = RobotConfig.SHOOTER_TARGET_RPM;
    private int target = 0;
    private boolean photo = false;
    private String status = "";

    // PIDF measurements
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private final ElapsedTime dipTimer = new ElapsedTime();
    private final ElapsedTime calmTimer = new ElapsedTime();
    private boolean waitingForSpeed = false, inDip = false, wasAtSpeed = false;
    private double spinUpMs = 0, recoveryMs = 0, dipLowest = 0, lowestThisDip = 0, worstRecoveryMs = 0;
    private double avgErrLeft = 0, avgErrRight = 0, lastTarget = 0;
    private boolean errMeasured = false;
    // Feedforward-only test: P/I/D switched off so the steady error shows how good kV is.
    private boolean ffOnly = false;
    private double savedKp, savedKi, savedKd;
    private int shots = 0;

    // AUTO kS/kV: run fixed powers, read the RPM each one gives, fit power = kS + kV * rpm.
    private static final double[] AUTO_POWERS = {0.40, 0.60, 0.85}; // at 12 V
    private static final double AUTO_SETTLE_S = 2.5, AUTO_SAMPLE_S = 1.0;
    private VoltageSensor battery;
    private boolean autoFf = false;
    private int autoStep = 0, autoSamples = 0;
    private double autoSumL = 0, autoSumR = 0;
    private final double[] autoRpmL = new double[AUTO_POWERS.length], autoRpmR = new double[AUTO_POWERS.length];
    private final ElapsedTime autoTimer = new ElapsedTime();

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
        battery = hardwareMap.voltageSensor.iterator().next();
        vision = new VisionSubsystem(hardwareMap);
        targeting = new TargetingSubsystem(vision);
        applyTarget();
        load();

        menu.add("Piece", () -> isPollen ? "POLLEN" : "NECTAR",
                        () -> { isPollen = !isPollen; clearStats(); },
                        () -> { isPollen = !isPollen; clearStats(); })
            .add("RPM (+/-25)", () -> String.format(Locale.US, "%.0f", currentRpm()),
                        () -> nudgeRpm(25), () -> nudgeRpm(-25))
            .add("RPM (+/-100)", () -> String.format(Locale.US, "%.0f", currentRpm()),
                        () -> nudgeRpm(100), () -> nudgeRpm(-100))
            .add("RPM source", () -> useMap ? "MAP (test it)" : "MANUAL",
                        () -> useMap = !useMap, () -> useMap = !useMap)
            .add("AUTO kS/kV (RIGHT=start)", () -> autoFf ? "RUNNING - RB cancels" : "ready",
                        this::startAutoFf, this::startAutoFf)
            .add("kV test (P/I/D off)", () -> ffOnly ? "ON - P/I/D are 0" : "OFF",
                        this::toggleFfOnly, this::toggleFfOnly)
            .add("kP (+/-0.0005)", () -> String.format(Locale.US, "%.5f", RobotConfig.SHOOTER_KP),
                        () -> RobotConfig.SHOOTER_KP += 0.0005,
                        () -> RobotConfig.SHOOTER_KP = Math.max(0, RobotConfig.SHOOTER_KP - 0.0005))
            .add("kI (+/-0.0001)", () -> String.format(Locale.US, "%.5f", RobotConfig.SHOOTER_KI),
                        () -> RobotConfig.SHOOTER_KI += 0.0001,
                        () -> RobotConfig.SHOOTER_KI = Math.max(0, RobotConfig.SHOOTER_KI - 0.0001))
            .add("kD (+/-0.00002)", () -> String.format(Locale.US, "%.5f", RobotConfig.SHOOTER_KD),
                        () -> RobotConfig.SHOOTER_KD += 0.00002,
                        () -> RobotConfig.SHOOTER_KD = Math.max(0, RobotConfig.SHOOTER_KD - 0.00002))
            .add("Left kS (+/-0.005)", () -> String.format(Locale.US, "%.4f", RobotConfig.SHOOTER_LEFT_KS),
                        () -> RobotConfig.SHOOTER_LEFT_KS += 0.005,
                        () -> RobotConfig.SHOOTER_LEFT_KS = Math.max(0, RobotConfig.SHOOTER_LEFT_KS - 0.005))
            .add("Left kV (+/-0.000002)", () -> String.format(Locale.US, "%.7f", RobotConfig.SHOOTER_LEFT_KV),
                        () -> RobotConfig.SHOOTER_LEFT_KV += 0.000002,
                        () -> RobotConfig.SHOOTER_LEFT_KV = Math.max(0, RobotConfig.SHOOTER_LEFT_KV - 0.000002))
            .add("Right kS (+/-0.005)", () -> String.format(Locale.US, "%.4f", RobotConfig.SHOOTER_RIGHT_KS),
                        () -> RobotConfig.SHOOTER_RIGHT_KS += 0.005,
                        () -> RobotConfig.SHOOTER_RIGHT_KS = Math.max(0, RobotConfig.SHOOTER_RIGHT_KS - 0.005))
            .add("Right kV (+/-0.000002)", () -> String.format(Locale.US, "%.7f", RobotConfig.SHOOTER_RIGHT_KV),
                        () -> RobotConfig.SHOOTER_RIGHT_KV += 0.000002,
                        () -> RobotConfig.SHOOTER_RIGHT_KV = Math.max(0, RobotConfig.SHOOTER_RIGHT_KV - 0.000002))
            .add("Target (for LB aim)", () -> TARGET_NAMES[target],
                        () -> { target = (target + 1) % TARGET_NAMES.length; applyTarget(); },
                        () -> { target = (target + TARGET_NAMES.length - 1) % TARGET_NAMES.length; applyTarget(); });
    }

    @Override
    public void init_loop() {
        menu.update(gamepad1);
        telemetry.addLine("TUNE 6: Shot Map + PIDF.  Pick Piece + Target, then PLAY.");
        telemetry.addLine(status);
        telemetry.addData("Points loaded", "NECTAR %d   POLLEN %d", nectar.size(), pollen.size());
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

        // Drive + LB aim lock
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

        // Buttons
        if (gamepad1.optionsWasPressed()) photo = !photo;
        if (gamepad1.shareWasPressed()) clearStats();
        if (gamepad1.rightBumperWasPressed()) {
            if (autoFf) { autoFf = false; shooter.stop(); status = "AUTO kS/kV cancelled"; }
            else if (shooter.isSpinning()) shooter.stop();
            else { shooter.spinUp(); startSpinUpTimer(); }
        }
        if (gamepad1.triangleWasPressed()) savePoint();
        if (gamepad1.squareWasPressed()) undoPoint();

        // Shooter
        double rpm = currentRpm();
        if (Math.abs(rpm - lastTarget) >= RobotConfig.SHOOTER_RPM_TOLERANCE) {
            startSpinUpTimer(); // big new target -> time the step response (ignores small map drift)
            lastTarget = rpm;
        }
        shooter.setTargetRpm(rpm);
        if (autoFf) runAutoFf(); else shooter.update();

        boolean atSpeed = shooter.atSpeed();
        if (atSpeed && !wasAtSpeed) gamepad1.rumble(300);
        wasAtSpeed = atSpeed;

        if (gamepad1.cross) indexer.feed();
        else if (gamepad1.circle) indexer.negfeed();
        else indexer.stop();

        if (gamepad1.right_trigger > 0.1) intake.in();
        else if (gamepad1.left_trigger > 0.1) intake.reverse();
        else intake.stop();

        if (!autoFf) measure();

        if (photo) showPhoto(); else showMain();
        telemetry.update();
    }

    // ---------------------------------------------------------------- screens

    private void showMain() {
        if (autoFf) {
            telemetry.addLine("=== AUTO kS/kV running - keep the robot still, no balls in the shooter ===");
            telemetry.addData("Step", "%d of %d  (power %.2f)  %s", autoStep + 1, AUTO_POWERS.length,
                    AUTO_POWERS[autoStep], autoTimer.seconds() < AUTO_SETTLE_S ? "settling" : "measuring");
            telemetry.addData("Left / Right RPM", "%.0f / %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
            telemetry.addLine("RB = cancel");
            return;
        }
        telemetry.addData("PIECE", "%s      (OPTIONS = photo screen)", isPollen ? "POLLEN" : "NECTAR");
        if (targeting.hasDistance()) {
            telemetry.addData("DISTANCE", "%.1f in%s", targeting.getDistanceIn(),
                    targeting.hasTarget() ? "" : "  (last seen - TRIANGLE won't save)");
        } else {
            telemetry.addData("DISTANCE", "no tags - %s", vision.getRawStatus());
        }
        telemetry.addData("AIM", aimLock.isLocked()
                ? String.format(Locale.US, "LOCKED %+.1f deg %s", aimLock.getErrorDeg(),
                        Math.abs(aimLock.getErrorDeg()) < RobotConfig.AIM_TOLERANCE_DEG ? "ALIGNED" : "")
                : "hold LB to aim");
        telemetry.addData("RPM", "%.0f  (%s)   %s", shooter.getTargetRpm(),
                useMap && hasPoints() ? "from MAP" : "manual",
                !shooter.isSpinning() ? "flywheel OFF (RB)" : shooter.atSpeed() ? ">>> AT SPEED <<<" : "spinning up");
        telemetry.addData("Left  RPM / power", "%.0f / %.3f", shooter.getLeftRpm(), shooter.getLeftPower());
        telemetry.addData("Right RPM / power", "%.0f / %.3f", shooter.getRightRpm(), shooter.getRightPower());
        telemetry.addLine();
        telemetry.addLine("--- PIDF check (want: spin-up < 1000 ms, steady error within +/-30, recovery < 300 ms) ---");
        telemetry.addData("Spin-up", "%.0f ms", spinUpMs);
        if (!shooter.isSpinning()) {
            telemetry.addData("Steady error L / R", "flywheel off (RB)");
        } else if (waitingForSpeed) {
            telemetry.addData("Steady error L / R", "not at speed yet (now L %+.0f / R %+.0f)",
                    shooter.getLeftRpm() - shooter.getTargetRpm(), shooter.getRightRpm() - shooter.getTargetRpm());
        } else if (!errMeasured) {
            telemetry.addData("Steady error L / R", "settling...");
        } else {
            telemetry.addData("Steady error L / R", "%+.1f / %+.1f RPM%s", avgErrLeft, avgErrRight,
                    ffOnly ? "   <- tune kV with this" : "   (kP/kI hide kV errors: use \"kV test\")");
        }
        telemetry.addData("Last shot", "dropped to %.0f, back in %.0f ms   (worst %.0f, %d shots, SHARE resets)",
                dipLowest, recoveryMs, worstRecoveryMs, shots);
        telemetry.addData("Battery", "%.2f V", shooter.getVolts());
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "--- %s map: %d points   TRIANGLE save / SQUARE undo  %s ---",
                isPollen ? "POLLEN" : "NECTAR", points().size(), status));
        telemetry.addLine(pairs(points()));
        telemetry.addLine();
        menu.show(telemetry);
    }

    private void showPhoto() {
        telemetry.addLine("=== TAKE A PHOTO OF THIS (OPTIONS = back) ===");
        if (ffOnly) telemetry.addLine("!!! kV test is ON - turn it OFF first or KP/KI/KD show 0 !!!");
        telemetry.addLine(String.format(Locale.US, "KP %.5f  KI %.5f  KD %.5f",
                RobotConfig.SHOOTER_KP, RobotConfig.SHOOTER_KI, RobotConfig.SHOOTER_KD));
        telemetry.addLine(String.format(Locale.US, "LEFT  KS %.4f  KV %.7f",
                RobotConfig.SHOOTER_LEFT_KS, RobotConfig.SHOOTER_LEFT_KV));
        telemetry.addLine(String.format(Locale.US, "RIGHT KS %.4f  KV %.7f",
                RobotConfig.SHOOTER_RIGHT_KS, RobotConfig.SHOOTER_RIGHT_KV));
        telemetry.addLine(String.format(Locale.US, "spin-up %.0f ms  recovery worst %.0f ms  err %+.0f/%+.0f  batt %.2f V",
                spinUpMs, worstRecoveryMs, avgErrLeft, avgErrRight, shooter.getVolts()));
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "NECTAR (%d)  distance in : rpm", nectar.size()));
        telemetry.addLine(pairs(nectar));
        telemetry.addLine(String.format(Locale.US, "POLLEN (%d)  distance in : rpm", pollen.size()));
        telemetry.addLine(pairs(pollen));
        telemetry.addLine();
        telemetry.addLine("Also saved on the hub: " + FILE);
    }

    /** "36.0:2100   48.5:2250   60.0:2350" - three per line so 10 points fit on 4 lines. */
    private static String pairs(List<double[]> pts) {
        if (pts.isEmpty()) return "   (none yet)";
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < pts.size(); i++) {
            sb.append(String.format(Locale.US, "   %5.1f:%4.0f", pts.get(i)[0], pts.get(i)[1]));
            if (i % 3 == 2 && i < pts.size() - 1) sb.append('\n');
        }
        return sb.toString();
    }

    // ---------------------------------------------------------------- map

    private List<double[]> points() {
        return isPollen ? pollen : nectar;
    }

    private boolean hasPoints() {
        return !points().isEmpty();
    }

    private double mapRpm(double distanceIn) {
        List<double[]> pts = points();
        double[] d = new double[pts.size()], r = new double[pts.size()];
        for (int i = 0; i < pts.size(); i++) { d[i] = pts.get(i)[0]; r[i] = pts.get(i)[1]; }
        return ShotTable.rpmFor(distanceIn, d, r);
    }

    private double currentRpm() {
        if (useMap && hasPoints() && targeting.hasDistance()) return mapRpm(targeting.getDistanceIn());
        return manualRpm;
    }

    /** Nudging the RPM always goes to MANUAL, starting from whatever the map was giving. */
    private void nudgeRpm(double delta) {
        manualRpm = Range.clip(currentRpm() + delta, 0, RobotConfig.SHOOTER_MAX_RPM);
        useMap = false;
    }

    private void savePoint() {
        if (!targeting.hasTarget()) {
            status = "NOT SAVED: no tags in view";
            return;
        }
        double d = targeting.getDistanceIn();
        double rpm = shooter.getTargetRpm();
        List<double[]> pts = points();
        String what = "added";
        for (int i = pts.size() - 1; i >= 0; i--) {
            if (Math.abs(pts.get(i)[0] - d) < REPLACE_WITHIN_IN) { pts.remove(i); what = "replaced"; }
        }
        pts.add(new double[]{d, rpm});
        pts.sort((p, q) -> Double.compare(p[0], q[0]));
        save();
        status = String.format(Locale.US, "%s %.1f in : %.0f", what, d, rpm);
        gamepad1.rumbleBlips(2);
    }

    private void undoPoint() {
        List<double[]> pts = points();
        if (pts.isEmpty()) return;
        // remove the point closest to where the robot is now (or the last one if no tags)
        int idx = pts.size() - 1;
        if (targeting.hasDistance()) {
            double best = Double.MAX_VALUE;
            for (int i = 0; i < pts.size(); i++) {
                double e = Math.abs(pts.get(i)[0] - targeting.getDistanceIn());
                if (e < best) { best = e; idx = i; }
            }
        }
        double[] gone = pts.remove(idx);
        save();
        status = String.format(Locale.US, "removed %.1f in : %.0f", gone[0], gone[1]);
    }

    private void save() {
        try (FileWriter w = new FileWriter(FILE)) {
            w.write("piece, distance_in, rpm\n");
            for (double[] p : nectar) w.write(String.format(Locale.US, "NECTAR, %.1f, %.0f\n", p[0], p[1]));
            for (double[] p : pollen) w.write(String.format(Locale.US, "POLLEN, %.1f, %.0f\n", p[0], p[1]));
        } catch (Exception e) {
            status = "(file save failed - use the photo screen)";
        }
    }

    /** Picks up where the last session left off. */
    private void load() {
        File f = new File(FILE);
        if (!f.exists()) { status = "No saved map yet - starting fresh"; return; }
        try (BufferedReader r = new BufferedReader(new FileReader(f))) {
            String line;
            while ((line = r.readLine()) != null) {
                String[] parts = line.split(",");
                if (parts.length < 3) continue;
                String piece = parts[0].trim();
                if (!piece.equals("NECTAR") && !piece.equals("POLLEN")) continue;
                double[] p = {Double.parseDouble(parts[1].trim()), Double.parseDouble(parts[2].trim())};
                (piece.equals("POLLEN") ? pollen : nectar).add(p);
            }
            status = "Loaded last session from " + FILE;
        } catch (Exception e) {
            status = "Could not read " + FILE + " - starting fresh";
        }
    }

    // ---------------------------------------------------------------- PIDF measurement

    private void toggleFfOnly() {
        if (!ffOnly) {
            savedKp = RobotConfig.SHOOTER_KP; savedKi = RobotConfig.SHOOTER_KI; savedKd = RobotConfig.SHOOTER_KD;
            RobotConfig.SHOOTER_KP = 0; RobotConfig.SHOOTER_KI = 0; RobotConfig.SHOOTER_KD = 0;
        } else {
            RobotConfig.SHOOTER_KP = savedKp; RobotConfig.SHOOTER_KI = savedKi; RobotConfig.SHOOTER_KD = savedKd;
        }
        ffOnly = !ffOnly;
        errMeasured = false;
        calmTimer.reset();
    }

    private void startAutoFf() {
        if (autoFf) return;
        autoFf = true;
        autoStep = 0;
        autoSamples = 0; autoSumL = 0; autoSumR = 0;
        autoTimer.reset();
        status = "";
    }

    private void runAutoFf() {
        double volts = battery.getVoltage();
        double power = Range.clip(AUTO_POWERS[autoStep] * RobotConfig.SHOOTER_NOMINAL_VOLTS / volts, 0, 1);
        shooter.setRawPower(power);
        if (autoTimer.seconds() < AUTO_SETTLE_S) return;

        autoSumL += shooter.getLeftRpm();
        autoSumR += shooter.getRightRpm();
        autoSamples++;
        if (autoTimer.seconds() < AUTO_SETTLE_S + AUTO_SAMPLE_S) return;

        autoRpmL[autoStep] = autoSumL / autoSamples;
        autoRpmR[autoStep] = autoSumR / autoSamples;
        autoStep++;
        autoSamples = 0; autoSumL = 0; autoSumR = 0;
        autoTimer.reset();
        if (autoStep < AUTO_POWERS.length) return;

        // Done: straight-line fit of power vs RPM for each side
        autoFf = false;
        shooter.stop();
        double[] l = fitLine(autoRpmL), r = fitLine(autoRpmR);
        if (l == null || r == null) {
            status = "AUTO kS/kV failed: a wheel didn't speed up (check wiring/encoder)";
            return;
        }
        RobotConfig.SHOOTER_LEFT_KS = l[0];  RobotConfig.SHOOTER_LEFT_KV = l[1];
        RobotConfig.SHOOTER_RIGHT_KS = r[0]; RobotConfig.SHOOTER_RIGHT_KV = r[1];
        status = "AUTO kS/kV done - new values are in the menu";
        gamepad1.rumbleBlips(3);
    }

    /** Least-squares line power = kS + kV * rpm through the AUTO points. Returns {kS, kV} or null. */
    private static double[] fitLine(double[] rpms) {
        int n = rpms.length;
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        for (int i = 0; i < n; i++) {
            sx += rpms[i]; sy += AUTO_POWERS[i];
            sxx += rpms[i] * rpms[i]; sxy += rpms[i] * AUTO_POWERS[i];
        }
        double den = n * sxx - sx * sx;
        if (rpms[n - 1] - rpms[0] < 300 || Math.abs(den) < 1e-6) return null;
        double kV = (n * sxy - sx * sy) / den;
        double kS = (sy - kV * sx) / n;
        if (kV <= 0) return null;
        return new double[]{Math.max(0, kS), kV};
    }

    private void startSpinUpTimer() {
        spinUpTimer.reset();
        errMeasured = false;
        waitingForSpeed = true;
        inDip = false;
    }

    private void clearStats() {
        shots = 0;
        recoveryMs = 0;
        dipLowest = 0;
        worstRecoveryMs = 0;
    }

    private void measure() {
        if (!shooter.isSpinning()) return;
        double target = shooter.getTargetRpm();
        double slowest = Math.min(shooter.getLeftRpm(), shooter.getRightRpm());
        boolean reached = slowest >= target - RobotConfig.SHOOTER_RPM_TOLERANCE;

        if (!waitingForSpeed && !inDip && calmTimer.seconds() > 1.0) {
            if (!errMeasured) {  // first reading: start from the real error instead of easing up from 0
                avgErrLeft = shooter.getLeftRpm() - target;
                avgErrRight = shooter.getRightRpm() - target;
                errMeasured = true;
            }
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

    private void applyTarget() {
        vision.setAlliance(TARGET_ALLIANCE[target]);
        vision.setFixedCell(TARGET_CELL[target]);
    }

    @Override
    public void stop() {
        autoFf = false;
        if (ffOnly) toggleFfOnly(); // put P/I/D back so the next OpMode doesn't run with them at 0
        drive.stop();
        intake.stop();
        indexer.stop();
        shooter.stop();
    }
}
