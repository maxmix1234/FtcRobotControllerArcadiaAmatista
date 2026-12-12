package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Rojo - B6 Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoRedB6Tip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected Routine routine() { return Routine.B6_TIP; }
}
