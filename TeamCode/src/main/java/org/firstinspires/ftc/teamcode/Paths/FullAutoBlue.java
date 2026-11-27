package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/** Full Auto for BLUE: aligns to the BLUE goal tag and runs the BLUE paths. All the code is in FullAuto. */
@Autonomous(name = "Full Auto BLUE (shoot, sweep, shoot, park)", group = "Match")
public class FullAutoBlue extends FullAuto {
    public FullAutoBlue() {
        super(VisionSubsystem.Alliance.BLUE);
    }
}
