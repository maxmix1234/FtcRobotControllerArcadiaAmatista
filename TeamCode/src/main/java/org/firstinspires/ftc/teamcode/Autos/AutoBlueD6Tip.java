package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Azul - D6 2 Tips + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoBlueD6Tip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected Routine routine() { return Routine.C1_TIP; }
}
