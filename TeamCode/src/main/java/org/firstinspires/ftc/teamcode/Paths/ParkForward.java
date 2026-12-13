package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

@Autonomous(name = "Park Forward", group = "Match")
public class ParkForward extends LinearOpMode {

    private static final double SPEED = 0.90;

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        drive.setHeadingHold(false);

        double stick = Math.cbrt(SPEED);

        telemetry.addLine("Press start: drives forward at 90% until you press stop.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            drive.drive(stick, 0, 0);
            telemetry.addData("Driving forward", "%.0f%%", SPEED * 100);
            telemetry.update();
        }
        drive.drive(0, 0, 0);
    }
}
