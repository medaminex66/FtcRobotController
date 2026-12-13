package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "new_optimized_2tippath RED", group = "Match")
public class NewOptimized2TipPathRed extends NewOptimized2TipPath {
    public NewOptimized2TipPathRed() {
        super(VisionSubsystem.Alliance.RED);
    }
}
