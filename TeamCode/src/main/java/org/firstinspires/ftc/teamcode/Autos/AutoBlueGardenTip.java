package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Azul - Garden Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoBlueGardenTip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected Routine routine() { return Routine.GARDEN_TIP; }
}
