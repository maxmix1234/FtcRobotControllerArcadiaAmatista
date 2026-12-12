package org.firstinspires.ftc.teamcode.llantascorrectas;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.diagnostico.DiagnosticoChasis;

import java.util.Locale;

/**
 * Autónomo para las llantas en posición correcta: de lado a la izquierda ~10 cm y se detiene.
 * Mantiene el heading del arranque con el Pinpoint o la IMU (si hay). Cada corrida queda en
 * /sdcard/FIRST/arcadia_logs/auto_llantasok_*.csv.
 */
@Disabled // Oculto 12-dic: en la DS solo "TeleOp" y "Auto Izquierda 10 cm"
@Autonomous(name = "Auto Izquierda 10 cm (llantas OK)", group = "Competencia",
        preselectTeleOp = "Codigo (llantas OK)")
public class AutoIzquierdaLlantasOK extends LinearOpMode {

    /** Potencia máxima de las ruedas (0.45 ≈ lo mismo que el autónomo anterior). */
    public static double POTENCIA = 0.45;

    /** Tiempo moviéndose, en segundos. Calibrar en la cancha hasta que avance 10 cm. */
    public static double TIEMPO_SEG = 0.3;

    /** Subida suave al arrancar, en segundos. */
    public static double RAMPA_SEG = 0.15;

    /** true = mantener el heading del arranque (si hay Pinpoint o IMU). */
    public static boolean CORREGIR_GIRO = true;

    /** Giro por grado de error. */
    public static double KP_GIRO = 0.03;

    /** Giro máximo de la corrección. */
    public static double MAX_GIRO = 0.4;

    /** Si el error pasa de esto, la corrección se apaga y queda anotado en el log. */
    public static double ERROR_MAX_DEG = 25.0;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BR");
        ChasisCorrecto chasis = new ChasisCorrecto(fl, fr, bl, br,
                hardwareMap.voltageSensor.iterator().next());
        DiagnosticoChasis diag = new DiagnosticoChasis(hardwareMap, "auto_llantasok",
                fl, fr, bl, br);
        diag.nota(String.format(Locale.US,
                "POTENCIA %.2f TIEMPO %.2f RAMPA %.2f CORREGIR %b KP %.3f", POTENCIA,
                TIEMPO_SEG, RAMPA_SEG, CORREGIR_GIRO, KP_GIRO));

        while (!isStarted() && !isStopRequested()) {
            diag.actualizar();
            diag.registrar("INIT", null, 0);
            telemetry.addLine("Listo: izquierda ~10 cm (llantas OK)");
            telemetry.addData("Heading", "%s: %.1f°", diag.fuenteHeading(), diag.headingDeg());
            String alertaPuertos = diag.alertaPuertos();
            telemetry.addData("Puertos", alertaPuertos == null ? "OK (FL 0, FR 1, BL 2, BR 3)"
                    : "!! REVISAR CONFIGURACION: " + alertaPuertos);
            telemetry.addData("Log", diag.ruta());
            telemetry.update();
            sleep(50);
        }
        if (isStopRequested()) {
            diag.cerrar();
            return;
        }

        diag.actualizar();
        double inicio = diag.headingDeg();
        boolean corrigiendo = CORREGIR_GIRO && diag.tieneHeading();
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < TIEMPO_SEG) {
            diag.actualizar();
            double rampa = RAMPA_SEG > 0 ? Math.min(1.0, timer.seconds() / RAMPA_SEG) : 1.0;
            double giro = 0;
            if (corrigiendo) {
                double error = diferencia(diag.headingDeg(), inicio);   // + = contra reloj
                if (Math.abs(error) > ERROR_MAX_DEG) {
                    corrigiendo = false;
                    diag.nota(String.format(Locale.US, "Correccion APAGADA: error %.1f grados",
                            error));
                } else {
                    // Se fue contra reloj (error +) -> girar a favor del reloj (giro +)
                    giro = Math.max(-MAX_GIRO, Math.min(MAX_GIRO, KP_GIRO * error));
                }
            }
            chasis.mover(0, -1.0 * rampa, giro, POTENCIA);
            diag.registrar("MOVIENDO", chasis.ultimo(), giro);
            telemetry.addData("Moviendo", "%.2f / %.2f s", timer.seconds(), TIEMPO_SEG);
            telemetry.update();
        }

        while (opModeIsActive()) {   // quieto (BRAKE) hasta que acabe el autónomo
            chasis.detener();
            diag.actualizar();
            diag.registrar("QUIETO", chasis.ultimo(), 0);
            telemetry.addLine("Listo: detenido");
            telemetry.addData("Giro total", "%.1f°", diferencia(diag.headingDeg(), inicio));
            telemetry.addData("Ruedas", diag.resumen());
            telemetry.update();
            sleep(20);
        }
        diag.cerrar();
    }

    static double diferencia(double a, double b) {
        double d = a - b;
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }
}
