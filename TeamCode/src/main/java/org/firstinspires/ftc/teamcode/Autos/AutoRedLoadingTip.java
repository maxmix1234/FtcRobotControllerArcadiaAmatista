package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Rojo - Loading Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoRedLoadingTip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return true; }

    @Override
    protected Routine routine() { return Routine.LOADING_TIP; }
}
