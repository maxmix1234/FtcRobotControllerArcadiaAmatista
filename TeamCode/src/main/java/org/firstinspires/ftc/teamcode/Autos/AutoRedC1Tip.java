package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Rojo - C1 2 Tips + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoRedC1Tip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected Routine routine() { return Routine.C1_TIP; }
}
