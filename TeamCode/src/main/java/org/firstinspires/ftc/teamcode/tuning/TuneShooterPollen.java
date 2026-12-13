package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;

@TeleOp(name = "Tune POLLEN shooter (PIDF + trim)", group = "Tuning")
public class TuneShooterPollen extends TuneShooterPiece {
    public TuneShooterPollen() {
        super(ShooterTune.Piece.POLLEN);
    }
}
