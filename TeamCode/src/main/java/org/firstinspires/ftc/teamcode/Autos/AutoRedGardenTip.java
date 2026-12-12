package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Rojo - Garden Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoRedGardenTip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected Routine routine() { return Routine.GARDEN_TIP; }
}
