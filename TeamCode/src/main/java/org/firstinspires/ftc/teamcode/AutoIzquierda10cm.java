package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.diagnostico.DiagnosticoChasis;

/**
 * Autónomo: se mueve de lado hacia la izquierda unos 10 cm y se detiene. Nada más.
 * <p>
 * Mezcla las ruedas igual que ArcChasis.RobotCentric (mismas direcciones de motor, mismo 0.5 y
 * compensación de voltaje), pero calcula la potencia de cada rueda aquí para poder registrarla.
 * Si hay Pinpoint o IMU, corrige el giro mientras se desliza (mantiene el heading del arranque).
 * Cada corrida queda en /sdcard/FIRST/arcadia_logs/auto_izquierda_*.csv.
 */
@Autonomous(name = "Auto Izquierda 10 cm", group = "Competencia", preselectTeleOp = "TeleOp")
public class AutoIzquierda10cm extends LinearOpMode {

    /** Potencia del movimiento, de 0 a 1 (luego × 0.5 como en el TeleOp). */
    public static double POTENCIA = 0.9;

    /** Cuánto tiempo se mueve, en segundos. Ajustar en la cancha hasta que avance 10 cm. */
    public static double TIEMPO_SEG = 0.4;

    /** Subida suave de la potencia al arrancar, en segundos. */
    public static double RAMPA_SEG = 0.15;

    /** Dirección lateral: -1 = como el stick izquierdo a la izquierda. Si va a la DERECHA, +1. */
    public static double SIGNO_LATERAL = 1.0;   // 12-dic: en el TeleOp el lado salía al revés

    /** true = mantener el heading del arranque con el Pinpoint o la IMU (si hay). */
    public static boolean CORREGIR_GIRO = true;

    /** Corrección por grado de error (potencia de giro por grado). */
    public static double KP_GIRO = 0.03;

    /** Corrección máxima de giro. */
    public static double MAX_GIRO = 0.5;

    /**
     * Sentido de la corrección. Se averigua con "Prueba Ruedas" (dpad derecha): si con giro
     * positivo el heading BAJA (gira a favor del reloj), dejar +1; si SUBE, poner -1.
     */
    public static double GIRO_SIGNO = 1.0;   // 12-dic: con las direcciones probadas, +giro = a favor del reloj

    /** Si el error pasa de esto mientras corrige, la corrección se apaga (sentido equivocado). */
    public static double ERROR_MAX_DEG = 25.0;

    /** true = en vez de ir de lado, retrocede (no depende de las mecanum; mucho más recto). */
    public static boolean HACIA_ATRAS = false;

    @Override
    public void runOpMode() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BR");
        VoltageSensor voltaje = hardwareMap.voltageSensor.iterator().next();
        new ArcChasis(fl, fr, bl, br, voltaje);   // direcciones y freno, igual que el TeleOp
        DiagnosticoChasis diag = new DiagnosticoChasis(hardwareMap, "auto_izquierda",
                fl, fr, bl, br);
        diag.nota(String.format(java.util.Locale.US,
                "POTENCIA %.2f TIEMPO %.2f RAMPA %.2f SIGNO_LATERAL %.0f CORREGIR %b KP %.3f"
                        + " SIGNO_GIRO %.0f ATRAS %b", POTENCIA, TIEMPO_SEG, RAMPA_SEG,
                SIGNO_LATERAL, CORREGIR_GIRO, KP_GIRO, GIRO_SIGNO, HACIA_ATRAS));

        while (!isStarted() && !isStopRequested()) {
            diag.actualizar();
            diag.registrar("INIT", null, 0);
            telemetry.addLine("Listo: " + (HACIA_ATRAS ? "retrocede" : "izquierda") + " ~10 cm");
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
        double headingInicio = diag.headingDeg();
        boolean corrigiendo = CORREGIR_GIRO && diag.tieneHeading() && !HACIA_ATRAS;
        ElapsedTime timer = new ElapsedTime();
        double[] p = new double[4];

        while (opModeIsActive() && timer.seconds() < TIEMPO_SEG) {
            diag.actualizar();
            double rampa = RAMPA_SEG > 0 ? Math.min(1.0, timer.seconds() / RAMPA_SEG) : 1.0;
            double x = HACIA_ATRAS ? 0 : SIGNO_LATERAL * POTENCIA * rampa;
            double y = HACIA_ATRAS ? POTENCIA * rampa : 0;   // stick y positivo = atrás
            double rx = 0;
            if (corrigiendo) {
                double error = diferencia(diag.headingDeg(), headingInicio);  // + = contra reloj
                if (Math.abs(error) > ERROR_MAX_DEG) {
                    corrigiendo = false;
                    diag.nota(String.format(java.util.Locale.US,
                            "Correccion APAGADA: error %.1f grados (revisar GIRO_SIGNO)", error));
                } else {
                    rx = clamp(GIRO_SIGNO * KP_GIRO * error, MAX_GIRO);
                }
            }
            mezclar(x, y, rx, voltaje.getVoltage(), p);
            fl.setPower(p[0]);
            fr.setPower(p[1]);
            bl.setPower(p[2]);
            br.setPower(p[3]);
            diag.registrar("MOVIENDO", p, rx);
            telemetry.addData("Moviendo", "%.2f / %.2f s", timer.seconds(), TIEMPO_SEG);
            telemetry.update();
        }

        double[] cero = new double[4];
        while (opModeIsActive()) {   // quieto (BRAKE) hasta que acabe el autónomo
            fl.setPower(0);
            fr.setPower(0);
            bl.setPower(0);
            br.setPower(0);
            diag.actualizar();
            diag.registrar("QUIETO", cero, 0);
            telemetry.addLine("Listo: detenido");
            telemetry.addData("Giro total", "%.1f°", diferencia(diag.headingDeg(), headingInicio));
            telemetry.addData("Ruedas", diag.resumen());
            telemetry.addData("Log", diag.ruta());
            telemetry.update();
            sleep(20);
        }
        diag.cerrar();
    }

    /** Misma mezcla que ArcChasis.RobotCentric. Orden: FL, FR, BL, BR. */
    static void mezclar(double x, double y, double rx, double volts, double[] out) {
        double den = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
        double k = volts > 1.0 ? 12.0 / volts : 1.0;
        out[0] = (y + x + rx) * k / den * 0.5;
        out[1] = (y - x - rx) * k / den * 0.5;
        out[2] = (y - x + rx) * k / den * 0.5;
        out[3] = (y + x - rx) * k / den * 0.5;
    }

    static double diferencia(double a, double b) {
        double d = a - b;
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    static double clamp(double v, double max) {
        return Math.max(-max, Math.min(max, v));
    }
}
