package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;

/**
 * Parking: drives straight forward at 90% until you press stop (or auto time runs out).
 * No Pedro Pathing, no heading hold: just the motors, same as TeleOp's left stick pushed up.
 */
@Autonomous(name = "Park Forward", group = "Match")
public class ParkForward extends LinearOpMode {

    private static final double SPEED = 0.90;   // motor power, 0..1

    @Override
    public void runOpMode() {
        DriveSubsystem drive = new DriveSubsystem(hardwareMap);
        drive.setFieldCentric(false);   // forward = the robot's own forward
        drive.setHeadingHold(false);    // nothing correcting it, just drive

        // TeleOp cubes the stick (power = stick^3), so undo that to get exactly SPEED.
        double stick = Math.cbrt(SPEED);

        telemetry.addLine("Press start: drives forward at 90% until you press stop.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            drive.drive(stick, 0, 0);   // same as TeleOp's left stick pushed up
            telemetry.addData("Driving forward", "%.0f%%", SPEED * 100);
            telemetry.update();
        }
        drive.drive(0, 0, 0);
    }
}
