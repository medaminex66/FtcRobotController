package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "Flower Auto BLUE (flower, garden, 3 shots, park)", group = "Match")
public class FlowerAutoBlue extends FlowerAuto {
    public FlowerAutoBlue() {
        super(VisionSubsystem.Alliance.BLUE);
    }
}
