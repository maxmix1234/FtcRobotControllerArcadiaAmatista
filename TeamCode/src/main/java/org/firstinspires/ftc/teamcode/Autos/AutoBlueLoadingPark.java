package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "Azul - Loading Leave + Park", group = "BioBuzz", preselectTeleOp = "Codigo")
public class AutoBlueLoadingPark extends AutoLoadingParkBase
{
    @Override
    protected boolean isRed() { return false; }
}
