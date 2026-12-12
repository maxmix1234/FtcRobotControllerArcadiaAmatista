package org.firstinspires.ftc.teamcode.Tests;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPose;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcPoint;

/**
 * Prueba de odometría y de direcciones, ANTES de correr cualquier autónomo.
 *
 * 1) ODOMETRÍA (robot en el piso, empújalo con la mano, motores apagados):
 *      - Empuja el robot hacia ADELANTE      -> X debe SUBIR.
 *      - Empújalo hacia su IZQUIERDA         -> Y debe SUBIR.
 *      - Gíralo en sentido ANTIHORARIO       -> Heading debe SUBIR.
 *    Si algo baja en vez de subir, cambia la dirección de ese encoder en ArcPoint.configureOdo().
 *    Empuja 24 in (una baldosa) en línea recta: X debe marcar ~24. Si no, revisa el tipo de pod.
 *    Gira 360° y vuelve al mismo lugar: X y Y deben quedar cerca de 0. Si no, revisa los offsets.
 *
 * 2) DIRECCIONES DEL CHASIS (robot SOBRE BLOQUES, ruedas en el aire):
 *      - D-pad arriba / abajo     -> autoDrive adelante / atrás
 *      - D-pad izquierda / derecha-> autoDrive izquierda / derecha (deslizar)
 *      - LB / RB                  -> autoDrive giro antihorario / horario
 *    Si el robot se mueve al revés en un eje, cambia FORWARD_SIGN, LEFT_SIGN o CCW_SIGN en ArcChasis.
 *
 * 3) CADA RUEDA SOLA (robot sobre bloques):  X = FL,  Y = FR,  A = BL,  B = BR.
 *    Con potencia positiva cada rueda debe girar "hacia adelante". Si una gira al revés,
 *    corrige su dirección en ArcChasis.configureMotors() (revisa sobre todo BL).
 *
 *  START (en el gamepad) = reiniciar la posición a 0, 0, 0.
 */
@TeleOp(name = "Prueba - Odometria y direcciones", group = "Pruebas")
public class PruebaOdometria extends LinearOpMode
{
    private static final double TEST_POWER = 0.3;

    @Override
    public void runOpMode()
    {
        DcMotorEx FL = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx FR = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx BL = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx BR = hardwareMap.get(DcMotorEx.class, "BR");
        VoltageSensor voltage = hardwareMap.voltageSensor.iterator().next();
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        // Mismas clases que usan los autónomos: así se prueba la configuración real
        ArcChasis chasis = new ArcChasis(FL, FR, BL, BR, voltage);
        ArcPoint odometry = new ArcPoint(pinpoint);

        telemetry.addLine("Listo. Lee las instrucciones al inicio de PruebaOdometria.java");
        telemetry.addLine("Odometría: empuja el robot con la mano. Direcciones: robot SOBRE BLOQUES.");
        telemetry.update();

        waitForStart();

        boolean lastStart = false;

        while (opModeIsActive())
        {
            odometry.update();
            ArcPose p = odometry.getPose();

            // Reiniciar posición
            if (gamepad1.start && !lastStart)
            {
                odometry.reset();
                sleep(300);   // la IMU del Pinpoint se recalibra
            }
            lastStart = gamepad1.start;

            // ----- Pruebas de movimiento (solo mientras se mantiene el botón) -----
            String test = "ninguna (motores apagados)";
            double fl = 0, fr = 0, bl = 0, br = 0;
            boolean single = false;

            if (gamepad1.x)      { fl = TEST_POWER; single = true; test = "rueda FL sola"; }
            else if (gamepad1.y) { fr = TEST_POWER; single = true; test = "rueda FR sola"; }
            else if (gamepad1.a) { bl = TEST_POWER; single = true; test = "rueda BL sola"; }
            else if (gamepad1.b) { br = TEST_POWER; single = true; test = "rueda BR sola"; }

            if (single)
            {
                FL.setPower(fl);
                FR.setPower(fr);
                BL.setPower(bl);
                BR.setPower(br);
            }
            else if (gamepad1.dpad_up)    { chasis.autoDrive( TEST_POWER, 0, 0); test = "autoDrive ADELANTE"; }
            else if (gamepad1.dpad_down)  { chasis.autoDrive(-TEST_POWER, 0, 0); test = "autoDrive ATRÁS"; }
            else if (gamepad1.dpad_left)  { chasis.autoDrive(0,  TEST_POWER, 0); test = "autoDrive IZQUIERDA"; }
            else if (gamepad1.dpad_right) { chasis.autoDrive(0, -TEST_POWER, 0); test = "autoDrive DERECHA"; }
            else if (gamepad1.left_bumper)  { chasis.autoDrive(0, 0,  TEST_POWER); test = "autoDrive GIRO ANTIHORARIO"; }
            else if (gamepad1.right_bumper) { chasis.autoDrive(0, 0, -TEST_POWER); test = "autoDrive GIRO HORARIO"; }
            else chasis.stop();

            // ----- Telemetría -----
            telemetry.addData("Pinpoint", pinpoint.getDeviceStatus());
            telemetry.addData("X (in)", "%.2f   (adelante = sube)", p.x / 25.4);
            telemetry.addData("Y (in)", "%.2f   (izquierda = sube)", p.y / 25.4);
            telemetry.addData("Heading (°)", "%.1f   (antihorario = sube)", p.getHeadingDegrees());
            telemetry.addData("Encoder X / Y (ticks)", "%d / %d", pinpoint.getEncoderX(), pinpoint.getEncoderY());
            telemetry.addLine();
            telemetry.addData("Prueba activa", test);
            telemetry.addLine("D-pad: adelante/atrás/izq/der · LB/RB: girar");
            telemetry.addLine("X=FL  Y=FR  A=BL  B=BR (cada rueda sola) · START: reiniciar 0,0,0");
            telemetry.update();
        }

        chasis.stop();
    }
}
