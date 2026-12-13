package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "new_optimized_2tippath BLUE", group = "Match")
public class NewOptimized2TipPathBlue extends NewOptimized2TipPath {
    public NewOptimized2TipPathBlue() {
        super(VisionSubsystem.Alliance.BLUE);
    }
}
