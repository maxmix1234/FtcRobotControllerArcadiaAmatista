package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Azul - E1 Tip + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoBlueE1Tip extends BioBuzzAutoBase
{
    @Override
    protected boolean isRed() { return false; }

    @Override
    protected Routine routine() { return Routine.B6_TIP; }
}
