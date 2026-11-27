package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/** Full Auto for RED: aligns to the RED goal tag and runs the RED paths. All the code is in FullAuto. */
@Autonomous(name = "Full Auto RED (shoot, sweep, shoot, park)", group = "Match")
public class FullAutoRed extends FullAuto {
    public FullAutoRed() {
        super(VisionSubsystem.Alliance.RED);
    }
}
