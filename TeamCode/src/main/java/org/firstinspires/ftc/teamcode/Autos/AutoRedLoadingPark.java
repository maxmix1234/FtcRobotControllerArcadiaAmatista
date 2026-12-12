package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Rojo - Loading Leave + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoRedLoadingPark extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected Routine routine() { return Routine.LOADING_PARK; }
}
