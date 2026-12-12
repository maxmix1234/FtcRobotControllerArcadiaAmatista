package org.firstinspires.ftc.teamcode.ArcPlanner.Path;

import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPose;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPID;

/**
 * Clase encargada de seguir trayectorias y puntos objetivo utilizando controladores PID
 * para posición y orientación, interactuando directamente con el chasis del robot.
 *
 * Convención de coordenadas (la misma del Pinpoint):
 *   - Posición en milímetros, heading en radianes.
 *   - Heading positivo = giro antihorario (CCW).
 *   - En el marco del robot: X = adelante, Y = izquierda.
 */
public class ArcFollower
{
    private ArcPID driveController, headingController;
    private ArcChasis chasis;
    private double posTolerance = 15.0;              // mm
    private double headTolerance = Math.toRadians(2);
    private double maxPower = 0.8;

    // Objetivo anterior, para reiniciar los PID cuando cambia el objetivo
    private ArcPose lastTarget = null;

    /**
     * Constructor que inicializa el seguidor con los controladores PID de distancia y heading,
     * configurando valores iniciales de tolerancias y compensación estática.
     */
    public ArcFollower(ArcChasis chasis)
    {
        this.chasis = chasis;

        // kP de distancia en potencia por mm: 0.004 -> potencia completa a ~250 mm (10 in) del objetivo
        this.driveController = new ArcPID(0.004, 0, 0.0002);
        this.headingController = new ArcPID(1.2, 0, 0.05);

        setAllTolerances(15.0, Math.toRadians(2));
        setAllStaticComp(0.05, 0.08);
    }

    /**
     * Verifica si el robot aún se encuentra navegando hacia el objetivo,
     * evaluando si la distancia o el error angular superan las tolerancias permitidas.
     */
    public boolean isBusy(ArcPose current, ArcPose target) {
        if (target == null) return false;

        double distance = Math.hypot(target.x - current.x, target.y - current.y);
        double angleError = angleWrap(target.heading - current.heading);

        // El seguidor está ocupado si la distancia es mayor a la tolerancia
        // O si el ángulo aún no está en rango.
        return (distance > posTolerance || Math.abs(angleError) > headTolerance);
    }

    /**
     * Configura la tolerancia para considerar que se ha llegado al objetivo en posición y orientación.
     */
    public void setAllTolerances(double posTolerance, double headingTolerance) {
        this.posTolerance = posTolerance;
        this.headTolerance = headingTolerance;
        // Los PID dejan de empujar un poco antes de la tolerancia de llegada
        driveController.setTolerance(posTolerance * 0.5);
        headingController.setTolerance(headingTolerance * 0.5);
    }

    /**
     * Configura el kS (Feedforward) para vencer la fricción estática en los motores.
     */
    public void setAllStaticComp(double driveKS, double headingKS) {
        driveController.setFeedforward(driveKS);
        headingController.setFeedforward(headingKS);
    }

    /**
     * Configura los límites de la suma integral para evitar el windup en los controladores.
     */
    public void setAllIntegralLimits(double limit) {
        driveController.setIntegralLimit(limit);
        headingController.setIntegralLimit(limit);
    }

    /**
     * Potencia máxima de traslación (0 a 1).
     */
    public void setMaxPower(double maxPower) {
        this.maxPower = maxPower;
    }

    /**
     * Actualiza el movimiento del chasis en cada ciclo de control calculando los vectores de velocidad
     * mediante los controladores PID hacia el punto objetivo (target) basándose en la pose actual (current).
     */
    public void update(ArcPose current, ArcPose target)
    {
        if (target == null)
        {
            chasis.stop();
            return;
        }

        if (target != lastTarget)
        {
            driveController.reset();
            headingController.reset();
            lastTarget = target;
        }

        // Error en el marco del campo
        double dx = target.x - current.x;
        double dy = target.y - current.y;
        double distance = Math.hypot(dx, dy);

        // Potencia de traslación según la distancia restante
        double speed = Math.min(driveController.calculate(distance, 0), maxPower);

        // Dirección hacia el objetivo, rotada al marco del robot (X adelante, Y izquierda)
        double forward = 0, left = 0;
        if (distance > 1e-6)
        {
            double cos = Math.cos(current.heading);
            double sin = Math.sin(current.heading);
            forward = ( dx * cos + dy * sin) / distance * speed;
            left    = (-dx * sin + dy * cos) / distance * speed;
        }

        // Giro: error positivo -> girar antihorario
        double angleError = angleWrap(target.heading - current.heading);
        double turn = headingController.calculate(angleError, 0);

        // Si falta girar mucho, avanzar más lento para no desviarse
        if (Math.abs(angleError) > Math.toRadians(20)) {
            forward *= 0.5;
            left *= 0.5;
        }

        chasis.autoDrive(forward, left, turn);
    }

    private static double angleWrap(double angle)
    {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
