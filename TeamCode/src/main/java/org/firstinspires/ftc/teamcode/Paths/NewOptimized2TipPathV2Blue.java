package org.firstinspires.ftc.teamcode.Paths;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

@Autonomous(name = "new_optimized_2tippath v2 BLUE", group = "Match")
public class NewOptimized2TipPathV2Blue extends NewOptimized2TipPath {
    public NewOptimized2TipPathV2Blue() {
        super(VisionSubsystem.Alliance.BLUE, true);
    }
}
