package org.firstinspires.ftc.teamcode.diagnostico;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Registro de diagnóstico del chasis: en cada ciclo guarda en un CSV lo que se le mandó a cada
 * rueda y lo que hizo de verdad (potencia, corriente, encoder, velocidad), la batería y el
 * heading (del Pinpoint si está conectado, si no de la IMU del hub).
 * <p>
 * Los archivos quedan en el robot en {@code /sdcard/FIRST/arcadia_logs/}. Para bajarlos con la
 * laptop conectada al Wi-Fi del Control Hub:
 * <pre>
 *   adb connect 192.168.43.1:5555
 *   adb pull /sdcard/FIRST/arcadia_logs
 * </pre>
 */
public class DiagnosticoChasis {

    /** Corriente mínima para decir que a un motor sí le llega energía (A). */
    public static double CORRIENTE_MIN_A = 0.10;

    private final DcMotorEx[] motores;
    private static final String[] NOMBRES = {"FL", "FR", "BL", "BR"};
    private final VoltageSensor bateria;
    private final GoBildaPinpointDriver pinpoint;
    private final IMU imu;
    private final ElapsedTime reloj = new ElapsedTime();
    private FileWriter archivo;
    private String ruta = "(sin archivo)";
    private int filas = 0;
    private double headingDeg = Double.NaN;
    private double xMm = Double.NaN;
    private double yMm = Double.NaN;

    /** Máximo de corriente vista por rueda en esta corrida (A), para el resumen. */
    private final double[] corrienteMax = new double[4];
    private final int[] encoderInicio = new int[4];

    public DiagnosticoChasis(HardwareMap hw, String nombreCorrida,
                             DcMotorEx fl, DcMotorEx fr, DcMotorEx bl, DcMotorEx br) {
        motores = new DcMotorEx[]{fl, fr, bl, br};
        bateria = hw.voltageSensor.iterator().next();

        // Pinpoint con cualquier nombre en la configuración; si no hay, la IMU del hub
        List<GoBildaPinpointDriver> pinpoints = hw.getAll(GoBildaPinpointDriver.class);
        pinpoint = pinpoints.isEmpty() ? null : pinpoints.get(0);
        IMU imuEncontrada = null;
        if (pinpoint != null) {
            pinpoint.resetPosAndIMU();
        } else {
            List<IMU> imus = hw.getAll(IMU.class);
            if (!imus.isEmpty()) {
                imuEncontrada = imus.get(0);
                // Hub plano. Solo usamos el giro sobre el eje vertical (yaw).
                imuEncontrada.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
                imuEncontrada.resetYaw();
            }
        }
        imu = imuEncontrada;

        for (int i = 0; i < 4; i++) {
            encoderInicio[i] = motores[i].getCurrentPosition();
        }
        abrir(nombreCorrida);
    }

    /**
     * Puertos donde el equipo conectó los motores del chasis (12-dic): FL = 0, FR = 1, BL = 2,
     * BR = 3. Si la configuración del Control Hub los tiene con otro nombre, alertaPuertos() avisa.
     */
    public static int[] PUERTOS_ESPERADOS = {0, 1, 2, 3};

    /**
     * null si cada motor está en su puerto; si no, un texto como "FL en puerto 2 (debe ser 0)"
     * para mostrar en la DS. Con nombres cruzados en la configuración el robot se mueve mal.
     */
    public String alertaPuertos() {
        StringBuilder sb = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            int puerto = motores[i].getPortNumber();
            if (puerto != PUERTOS_ESPERADOS[i]) {
                if (sb.length() > 0) sb.append("; ");
                sb.append(String.format(Locale.US, "%s en puerto %d (debe ser %d)", NOMBRES[i],
                        puerto, PUERTOS_ESPERADOS[i]));
            }
        }
        return sb.length() == 0 ? null : sb.toString();
    }

    /** "Pinpoint", "IMU del hub" o "ninguno". */
    public String fuenteHeading() {
        return pinpoint != null ? "Pinpoint" : imu != null ? "IMU del hub" : "ninguno";
    }

    public boolean tieneHeading() {
        return pinpoint != null || imu != null;
    }

    /** Heading en grados, positivo = contra reloj. NaN si no hay sensor. Llamar actualizar() antes. */
    public double headingDeg() {
        return headingDeg;
    }

    public String ruta() {
        return ruta;
    }

    /** Lee el sensor de heading. Llamar una vez por ciclo. */
    public void actualizar() {
        if (pinpoint != null) {
            pinpoint.update();
            Pose2D pose = pinpoint.getPosition();
            headingDeg = pose.getHeading(AngleUnit.DEGREES);
            xMm = pose.getX(DistanceUnit.MM);
            yMm = pose.getY(DistanceUnit.MM);
        } else if (imu != null) {
            headingDeg = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        }
    }

    /**
     * Guarda una fila. {@code mandado} = potencias que se mandaron (FL, FR, BL, BR), antes de la
     * dirección del motor.
     */
    public void registrar(String fase, double[] mandado, double correccionGiro) {
        if (archivo == null) {
            return;
        }
        StringBuilder fila = new StringBuilder();
        fila.append(String.format(Locale.US, "%.3f,%s", reloj.seconds(), fase));
        for (int i = 0; i < 4; i++) {
            fila.append(String.format(Locale.US, ",%.3f", mandado == null ? 0 : mandado[i]));
        }
        for (DcMotorEx m : motores) {
            fila.append(String.format(Locale.US, ",%.3f", m.getPower()));
        }
        for (int i = 0; i < 4; i++) {
            double a = motores[i].getCurrent(CurrentUnit.AMPS);
            corrienteMax[i] = Math.max(corrienteMax[i], a);
            fila.append(String.format(Locale.US, ",%.2f", a));
        }
        for (DcMotorEx m : motores) {
            fila.append(',').append(m.getCurrentPosition());
        }
        for (DcMotorEx m : motores) {
            fila.append(String.format(Locale.US, ",%.0f", m.getVelocity()));
        }
        fila.append(String.format(Locale.US, ",%.2f,%.2f,%.1f,%.1f,%.3f%n",
                bateria.getVoltage(), headingDeg, xMm, yMm, correccionGiro));
        try {
            archivo.write(fila.toString());
            if (++filas % 25 == 0) {
                archivo.flush();
            }
        } catch (IOException e) {
            archivo = null;
        }
    }

    /** Una línea de texto en el CSV (por ejemplo un resumen), con la columna fase = NOTA. */
    public void nota(String texto) {
        if (archivo == null) {
            return;
        }
        try {
            archivo.write(String.format(Locale.US, "%.3f,NOTA: %s%n", reloj.seconds(),
                    texto.replace(',', ';')));
            archivo.flush();
        } catch (IOException e) {
            archivo = null;
        }
    }

    /** Resumen por rueda: corriente máxima y cuánto se movió su encoder. */
    public String resumen() {
        StringBuilder r = new StringBuilder();
        for (int i = 0; i < 4; i++) {
            int mov = motores[i].getCurrentPosition() - encoderInicio[i];
            r.append(String.format(Locale.US, "%s %.2f A enc %+d%s", NOMBRES[i], corrienteMax[i],
                    mov, corrienteMax[i] < CORRIENTE_MIN_A ? " (SIN CORRIENTE)" : ""));
            if (i < 3) {
                r.append(" | ");
            }
        }
        return r.toString();
    }

    public void cerrar() {
        if (archivo == null) {
            return;
        }
        nota("RESUMEN " + resumen());
        try {
            archivo.close();
        } catch (IOException ignored) {
            // nada más que hacer
        }
        archivo = null;
    }

    private void abrir(String nombreCorrida) {
        try {
            File carpeta = new File(AppUtil.ROOT_FOLDER, "arcadia_logs");
            //noinspection ResultOfMethodCallIgnored
            carpeta.mkdirs();
            String sello = new SimpleDateFormat("yyyyMMdd_HHmmss", Locale.US).format(new Date());
            File f = new File(carpeta, nombreCorrida + "_" + sello + ".csv");
            archivo = new FileWriter(f);
            ruta = f.getAbsolutePath();
            StringBuilder h = new StringBuilder("t_s,fase");
            for (String n : NOMBRES) h.append(",mandado_").append(n);
            for (String n : NOMBRES) h.append(",potencia_").append(n);
            for (String n : NOMBRES) h.append(",amperes_").append(n);
            for (String n : NOMBRES) h.append(",encoder_").append(n);
            for (String n : NOMBRES) h.append(",vel_tps_").append(n);
            h.append(",bateria_v,heading_deg,x_mm,y_mm,correccion_giro\n");
            archivo.write(h.toString());
            for (int i = 0; i < 4; i++) {
                archivo.write(String.format(Locale.US, "0,NOTA: %s en puerto %d; direccion %s%n",
                        NOMBRES[i], motores[i].getPortNumber(), motores[i].getDirection()));
            }
            String alerta = alertaPuertos();
            archivo.write("0,NOTA: puertos " + (alerta == null ? "OK (FL 0; FR 1; BL 2; BR 3)"
                    : "MAL: " + alerta) + "\n");
            archivo.write("0,NOTA: heading de " + fuenteHeading() + "\n");
        } catch (IOException e) {
            archivo = null;
            ruta = "(no se pudo crear: " + e.getMessage() + ")";
        }
    }
}
