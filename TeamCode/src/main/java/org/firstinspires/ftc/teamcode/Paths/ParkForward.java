package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RampSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RevServoSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.RobotConfig;

@Autonomous(name = "Park Forward", group = "Match")
public class ParkForward extends LinearOpMode {

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);
        drive.setHeadingHold(false);

        double stick = Math.cbrt(RobotConfig.PARK_FORWARD_SPEED);

        telemetry.addLine("Press start: drives forward until you press stop.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) return;
        new RampSubsystem(hardwareMap).hold();
        new RevServoSubsystem(hardwareMap).hold();

        while (opModeIsActive()) {
            drive.drive(stick, 0, 0);
            telemetry.addData("Driving forward", "%.0f%%", RobotConfig.PARK_FORWARD_SPEED * 100);
            telemetry.update();
        }
        drive.drive(0, 0, 0);
    }
}
