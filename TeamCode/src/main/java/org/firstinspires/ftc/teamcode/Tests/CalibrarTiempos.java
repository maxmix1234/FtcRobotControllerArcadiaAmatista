package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.Autos.BioBuzzAutoBase;

/**
 * Mide los 3 números de calibración de los autónomos por tiempo (BioBuzzAutoBase), con batería cargada.
 * Pon el robot en el piso, marca dónde empieza y presiona:
 *
 *   A = ADELANTE durante TEST_S segundos a DRIVE_POWER  -> mide las pulgadas que avanzó.
 *         ADELANTE_IN_POR_S = pulgadas / TEST_S
 *   X = DESLIZAR a la izquierda durante TEST_S segundos -> mide las pulgadas.
 *         LADO_IN_POR_S = pulgadas / TEST_S
 *   B = GIRO antihorario durante TEST_S segundos        -> mide los grados (vueltas x 360 + resto).
 *         GIRO_GRADOS_POR_S = grados / TEST_S
 *
 * Repite cada prueba 2 o 3 veces y usa el promedio. Después escribe los valores en BioBuzzAutoBase.
 * Y = probar un giro de 180° con la calibración actual (debe quedar mirando exactamente al revés).
 */
@TeleOp(name = "Prueba - Calibrar tiempos", group = "Pruebas")
public class CalibrarTiempos extends LinearOpMode
{
    private static final double TEST_S = 1.5;

    private ArcChasis chasis;

    @Override
    public void runOpMode()
    {
        DcMotorEx FL = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx FR = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx BL = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx BR = hardwareMap.get(DcMotorEx.class, "BR");
        VoltageSensor voltage = hardwareMap.voltageSensor.iterator().next();
        chasis = new ArcChasis(FL, FR, BL, BR, voltage);

        waitForStart();

        String ultima = "-";
        while (opModeIsActive())
        {
            double p = BioBuzzAutoBase.DRIVE_POWER;
            if (gamepad1.a)      { correr(p, 0, 0, TEST_S); ultima = "ADELANTE " + TEST_S + " s: mide pulgadas / " + TEST_S; }
            else if (gamepad1.x) { correr(0, p, 0, TEST_S); ultima = "DESLIZAR " + TEST_S + " s: mide pulgadas / " + TEST_S; }
            else if (gamepad1.b) { correr(0, 0, p, TEST_S); ultima = "GIRO " + TEST_S + " s: mide grados / " + TEST_S; }
            else if (gamepad1.y)
            {
                correr(0, 0, p, 180.0 / BioBuzzAutoBase.GIRO_GRADOS_POR_S);
                ultima = "GIRO 180° con la calibración actual";
            }

            telemetry.addLine("A = adelante   X = deslizar izq   B = girar   Y = probar 180°");
            telemetry.addData("Última prueba", ultima);
            telemetry.addData("DRIVE_POWER", p);
            telemetry.addData("Calibración actual", "adelante %.1f in/s  lado %.1f in/s  giro %.0f °/s",
                    BioBuzzAutoBase.ADELANTE_IN_POR_S, BioBuzzAutoBase.LADO_IN_POR_S, BioBuzzAutoBase.GIRO_GRADOS_POR_S);
            telemetry.addData("Batería", "%.1f V", voltage.getVoltage());
            telemetry.update();
        }
        chasis.stop();
    }

    private void correr(double forward, double left, double turn, double segundos)
    {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < segundos)
        {
            chasis.autoDrive(forward, left, turn);
        }
        chasis.stop();
        // Esperar a que suelten el botón para no repetir la prueba
        while (opModeIsActive() && (gamepad1.a || gamepad1.b || gamepad1.x || gamepad1.y)) idle();
    }
}
