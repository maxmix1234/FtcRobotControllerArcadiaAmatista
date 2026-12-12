package org.firstinspires.ftc.teamcode.llantascorrectas;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Chasis mecanum para cuando las llantas estén en su posición correcta (rodillos en "X" vistos
 * desde arriba). Convención única: potencia positiva = la rueda rueda hacia ADELANTE del robot.
 * <p>
 * Antes de usarlo, correr "Prueba Ruedas" con el robot levantado: cada botón debe hacer rodar su
 * rueda hacia adelante. Si alguna rueda gira hacia atrás, cambiar su REVERSA_ aquí abajo (es el
 * único lugar: lo usan el TeleOp, el autónomo y la prueba).
 */
public class ChasisCorrecto {

    // 12-dic, probado en la cancha: lado izquierdo REVERSE, lado derecho FORWARD para que
    // potencia positiva = adelante (ArcChasis usa lo contrario porque su "adelante" es el stick
    // crudo, que es negativo). Ajustar con "Prueba Ruedas" si alguna rueda gira hacia atrás.
    public static boolean REVERSA_FL = true;
    public static boolean REVERSA_FR = false;
    public static boolean REVERSA_BL = true;
    public static boolean REVERSA_BR = false;

    public static double VOLTAJE_NOMINAL = 12.0;

    private final DcMotorEx fl, fr, bl, br;
    private final VoltageSensor bateria;
    private final ElapsedTime relojVoltaje = new ElapsedTime();
    private double volts;
    private final double[] ultimo = new double[4];

    public ChasisCorrecto(DcMotorEx fl, DcMotorEx fr, DcMotorEx bl, DcMotorEx br,
                          VoltageSensor bateria) {
        this.fl = fl;
        this.fr = fr;
        this.bl = bl;
        this.br = br;
        this.bateria = bateria;
        fl.setDirection(dir(REVERSA_FL));
        fr.setDirection(dir(REVERSA_FR));
        bl.setDirection(dir(REVERSA_BL));
        br.setDirection(dir(REVERSA_BR));
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        volts = bateria.getVoltage();
    }

    /**
     * Mueve el robot. Valores de -1 a 1.
     *
     * @param adelante    + = hacia adelante
     * @param derecha     + = de lado a la derecha
     * @param giroHorario + = gira a favor del reloj
     * @param maxPotencia potencia máxima de una rueda (0.5 = como el TeleOp original)
     */
    public void mover(double adelante, double derecha, double giroHorario, double maxPotencia) {
        double den = Math.max(Math.abs(adelante) + Math.abs(derecha) + Math.abs(giroHorario), 1);
        // Compensación de batería DESPUÉS de normalizar, y el voltaje se lee 4 veces por
        // segundo (cada lectura es una consulta al hub y hace lento el ciclo).
        if (relojVoltaje.seconds() > 0.25) {
            volts = bateria.getVoltage();
            relojVoltaje.reset();
        }
        double k = maxPotencia * (volts > 1.0 ? VOLTAJE_NOMINAL / volts : 1.0);
        ruedas((adelante + derecha + giroHorario) / den * k,
                (adelante - derecha - giroHorario) / den * k,
                (adelante - derecha + giroHorario) / den * k,
                (adelante + derecha - giroHorario) / den * k);
    }

    /** Potencia directa a cada rueda (+ = hacia adelante), recortada a ±1. */
    public void ruedas(double pFL, double pFR, double pBL, double pBR) {
        ultimo[0] = recortar(pFL);
        ultimo[1] = recortar(pFR);
        ultimo[2] = recortar(pBL);
        ultimo[3] = recortar(pBR);
        fl.setPower(ultimo[0]);
        fr.setPower(ultimo[1]);
        bl.setPower(ultimo[2]);
        br.setPower(ultimo[3]);
    }

    public void detener() {
        ruedas(0, 0, 0, 0);
    }

    /** Lo último que se mandó a cada rueda: FL, FR, BL, BR (para el log). */
    public double[] ultimo() {
        return ultimo;
    }

    private static DcMotorSimple.Direction dir(boolean reversa) {
        return reversa ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
    }

    private static double recortar(double v) {
        return Math.max(-1.0, Math.min(1.0, v));
    }
}
