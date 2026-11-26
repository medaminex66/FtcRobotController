package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.DistanceRpm;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IndexerSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetingSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.io.FileWriter;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

@TeleOp(name = "Tune 5: Shot Curve", group = "Tuning")
public class Tune5ShotTable extends OpMode {
    private static final String FILE = "/sdcard/FIRST/shot_table.txt";

    private DriveSubsystem drive;
    private IntakeSubsystem intake;
    private IndexerSubsystem indexer;
    private ShooterSubsystem shooter;
    private VisionSubsystem vision;
    private TargetingSubsystem targeting;

    private double rpm = RobotConfig.SHOOTER_TARGET_RPM;
    private final List<double[]> points = new ArrayList<>();
    private String saveStatus = "";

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

        boolean aiming = gamepad1.left_bumper && targeting.hasTarget();
        if (aiming) {
            drive.driveWithTurn(gamepad1.left_stick_x, -gamepad1.left_stick_y, targeting.getAimTurn());
        } else {
            drive.drive(gamepad1.left_stick_x, -gamepad1.left_stick_y, gamepad1.right_stick_x);
        }

        if (gamepad1.dpadUpWasPressed()) rpm += 25;
        if (gamepad1.dpadDownWasPressed()) rpm -= 25;
        if (gamepad1.dpadRightWasPressed()) rpm += 100;
        if (gamepad1.dpadLeftWasPressed()) rpm -= 100;
        if (gamepad1.bWasPressed() && targeting.hasDistance()) rpm = DistanceRpm.rpmFor(targeting.getDistanceIn());

        shooter.setTargetRpm(rpm);
        if (gamepad1.right_bumper) shooter.spinUp(); else shooter.stop();
        shooter.update();

        if (gamepad1.a) indexer.feed(); else indexer.stop();
        if (gamepad1.right_trigger > 0.1) intake.in();
        else if (gamepad1.left_trigger > 0.1) intake.reverse();
        else intake.stop();

        if (gamepad1.yWasPressed() && targeting.hasTarget()) {
            points.add(new double[]{targeting.getDistanceIn(), rpm, vision.getTyDeg()});
            points.sort((p, q) -> Double.compare(p[0], q[0]));
            save();
        }
        if (gamepad1.xWasPressed() && !points.isEmpty()) {
            points.remove(points.size() - 1);
            save();
        }

        telemetry.addData("Vision", targeting.hasTarget() ? "CELL seen" : "NO TAGS - Y won't save");
        if (targeting.hasDistance()) {
            telemetry.addData("DISTANCE (in)", "%.1f", targeting.getDistanceIn());
            telemetry.addData("Aimed", targeting.isAimed() ? "YES" : "no (hold LB)");
            telemetry.addData("Nectar map says", "%.0f RPM  (B = use)", DistanceRpm.rpmFor(targeting.getDistanceIn()));
        }
        telemetry.addData("SHOOT RPM", "%.0f", rpm);
        telemetry.addData("Left / Right RPM", "%.0f / %.0f", shooter.getLeftRpm(), shooter.getRightRpm());
        telemetry.addData("At speed", shooter.atSpeed() ? "YES" : "no");
        telemetry.addLine();
        telemetry.addLine(String.format(Locale.US, "Saved points (%d)  Y = save, X = undo  %s", points.size(), saveStatus));
        telemetry.addLine("Type these into the Shot Curve page (distance, rpm):");
        telemetry.addLine(csvLines());
        telemetry.update();
    }

    /** One "distance, rpm" line per saved shot, ready to paste into the Shot Curve page. */
    private String csvLines() {
        StringBuilder sb = new StringBuilder();
        for (double[] p : points) {
            sb.append(String.format(Locale.US, "%.1f, %.0f\n", p[0], p[1]));
        }
        return sb.toString();
    }

    private void save() {
        try (FileWriter w = new FileWriter(FILE)) {
            w.write("distance_in, rpm, ty_deg\n");
            for (double[] p : points) {
                w.write(String.format(Locale.US, "%.1f, %.0f, %.2f\n", p[0], p[1], p[2]));
            }
            saveStatus = "(saved)";
        } catch (Exception e) {
            saveStatus = "(file save failed: copy from screen)";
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
