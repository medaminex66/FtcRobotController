package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "Full Auto BLUE (shoot, sweep, shoot, park)", group = "Match")
public class FullAutoBlue extends FullAuto {
    public FullAutoBlue() {
        super(VisionSubsystem.Alliance.BLUE);
    }
}
