package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.ShooterTune;

@TeleOp(name = "Tune NECTAR shooter (PIDF + trim)", group = "Tuning")
public class TuneShooterNectar extends TuneShooterPiece {
    public TuneShooterNectar() {
        super(ShooterTune.Piece.NECTAR);
    }
}
