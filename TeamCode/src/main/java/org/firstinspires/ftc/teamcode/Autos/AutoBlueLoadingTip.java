package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Azul - Loading Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoBlueLoadingTip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected Routine routine() { return Routine.LOADING_TIP; }
}
