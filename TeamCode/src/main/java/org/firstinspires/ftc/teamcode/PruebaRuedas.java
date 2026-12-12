package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.diagnostico.DiagnosticoChasis;
import org.firstinspires.ftc.teamcode.llantascorrectas.ChasisCorrecto;

/**
 * Prueba de ruedas, con las direcciones de ChasisCorrecto (las del TeleOp "llantas OK").
 * <p>
 * Robot LEVANTADO: Y = FL, B = FR, X = BL, A = BR. Cada rueda debe rodar hacia ADELANTE. Si una
 * rueda gira hacia atrás, cambiar su REVERSA_ en ChasisCorrecto. Si no gira y marca ~0 A, no le
 * llega energía (cable, puerto o nombre en la configuración).
 * <p>
 * Robot EN EL PISO: dpad arriba = adelante, dpad izquierda = de lado a la izquierda,
 * dpad derecha = gira a favor del reloj (el heading debe BAJAR).
 * Todo queda en /sdcard/FIRST/arcadia_logs/prueba_ruedas_*.csv.
 */
@Disabled // Oculto 12-dic: en la DS solo "TeleOp" y "Auto Izquierda 10 cm"
@TeleOp(name = "Prueba Ruedas", group = "Prueba")
public class PruebaRuedas extends LinearOpMode {

    /** Potencia de la rueda probada. */
    public static double POTENCIA = 0.3;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BR");
        ChasisCorrecto chasis = new ChasisCorrecto(fl, fr, bl, br,
                hardwareMap.voltageSensor.iterator().next());
        DiagnosticoChasis diag = new DiagnosticoChasis(hardwareMap, "prueba_ruedas",
                fl, fr, bl, br);

        telemetry.addLine("LEVANTADO: Y=FL B=FR X=BL A=BR (todas hacia ADELANTE)");
        telemetry.addLine("EN EL PISO: dpad arriba/izquierda/derecha");
        String alertaInicio = diag.alertaPuertos();
        telemetry.addData("Puertos", alertaInicio == null ? "OK (FL 0, FR 1, BL 2, BR 3)"
                : "!! REVISAR CONFIGURACION: " + alertaInicio);
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            String fase;
            if (gamepad1.dpad_up) {
                chasis.mover(1, 0, 0, POTENCIA);
                fase = "ADELANTE";
            } else if (gamepad1.dpad_left) {
                chasis.mover(0, -1, 0, 0.45);
                fase = "LATERAL_IZQUIERDA";
            } else if (gamepad1.dpad_right) {
                chasis.mover(0, 0, 1, POTENCIA);
                fase = "GIRO_HORARIO";
            } else {
                double p = POTENCIA;
                chasis.ruedas(gamepad1.y ? p : 0, gamepad1.b ? p : 0,
                        gamepad1.x ? p : 0, gamepad1.a ? p : 0);
                fase = gamepad1.y ? "RUEDA_FL" : gamepad1.b ? "RUEDA_FR"
                        : gamepad1.x ? "RUEDA_BL" : gamepad1.a ? "RUEDA_BR" : "QUIETO";
            }
            diag.actualizar();
            diag.registrar(fase, chasis.ultimo(), 0);

            telemetry.addLine("LEVANTADO: Y=FL B=FR X=BL A=BR (todas hacia ADELANTE)");
            telemetry.addLine("EN EL PISO: dpad arriba=adelante izq=lado der=giro horario");
            telemetry.addData("Prueba", fase);
            // ~0 A con potencia = no llega energía; varios A sin girar = trabada
            telemetry.addData("Amperes FL / FR / BL / BR", "%.2f / %.2f / %.2f / %.2f",
                    fl.getCurrent(CurrentUnit.AMPS), fr.getCurrent(CurrentUnit.AMPS),
                    bl.getCurrent(CurrentUnit.AMPS), br.getCurrent(CurrentUnit.AMPS));
            telemetry.addData("Encoder FL / FR / BL / BR", "%d / %d / %d / %d",
                    fl.getCurrentPosition(), fr.getCurrentPosition(),
                    bl.getCurrentPosition(), br.getCurrentPosition());
            String alertaPuertos = diag.alertaPuertos();
            telemetry.addData("Puertos", alertaPuertos == null ? "OK (FL 0, FR 1, BL 2, BR 3)"
                    : "!! REVISAR CONFIGURACION: " + alertaPuertos);
            telemetry.addData("Puerto FL / FR / BL / BR", "%d / %d / %d / %d",
                    fl.getPortNumber(), fr.getPortNumber(), bl.getPortNumber(),
                    br.getPortNumber());
            telemetry.addData("Heading", "%s: %.1f° (giro horario = baja)", diag.fuenteHeading(),
                    diag.headingDeg());
            telemetry.addData("Log", diag.ruta());
            telemetry.update();
        }
        chasis.detener();
        diag.cerrar();
    }
}
