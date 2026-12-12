package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPose;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcPoint;
import org.firstinspires.ftc.teamcode.ArcPlanner.Path.ArcFollower;

/**
 * Autónomo BIOBUZZ 2026-2027: LEAVE (3 pts) + PARK en el LOADING ZONE (5 pts).
 *
 * El robot empieza inclinado 45°, con una esquina tocando la pared de su alianza, justo debajo
 * del LOADING ZONE (lado del HIVE). Avanza 12 in en diagonal (LEAVE) y entra al LOADING ZONE
 * girando a 90° (PARK).
 *
 * Sistema de coordenadas del campo (pulgadas, campo de 144 x 144 in, origen en el centro):
 *   +X = hacia la pared AZUL (a la derecha visto desde el público)
 *   +Y = hacia la pared trasera (lejos del público)
 *   heading 0° = mirando a +X, positivo = antihorario
 * Campo: 144 x 144 in, 36 baldosas de 24 in.
 * Rojo: pared de alianza en x = -72, LOADING ZONE de 23 x 11 in pegada a x = -72, entre y = 24 y y = 47.
 *       FLOWER en la pared de la alianza en y ≈ -24 (posición aproximada, Figura 9-2).
 *       HIVE en el centro: marco de 49.5 x 39 in.
 * Azul: todo rotado 180° (x -> -x, y -> -y, heading + 180°).
 *
 * Medidas: FTC Competition Manual BIOBUZZ TU13, secciones 9.2, 9.3, 10.5.4 y Figura 9-2.
 */
public abstract class AutoLoadingParkBase extends LinearOpMode
{
    protected abstract boolean isRed();

    // ===== Medidas del robot (pulgadas): MÍDELAS en tu robot real =====
    // Mitad del largo (adelante-atrás) y mitad del ancho (izquierda-derecha) del chasis.
    public static double ROBOT_HALF_LENGTH = 9.0;
    public static double ROBOT_HALF_WIDTH  = 9.0;

    // Segundos de espera al inicio (por si el compañero de alianza necesita pasar primero)
    public static double START_DELAY_S = 0.0;

    // Tiempo máximo por tramo, para que un tramo trabado no se coma todo el AUTO
    public static double SEGMENT_TIMEOUT_S = 4.0;

    private static final double FIELD_HALF = 72.0;

    // Inclinación inicial (0° = mirando al HIVE de frente, positivo = antihorario)
    public static double START_HEADING_DEG = 45.0;

    // ===== Medidas del campo (manual BIOBUZZ TU13, sección 9.3 y Figura 9-2), lado ROJO =====
    // LOADING ZONE: 23 x 11 in pegada a la pared de la alianza, en la 2a baldosa desde la pared trasera.
    private static final double LOADING_ZONE_BOTTOM_Y = 24.0;   // borde del lado del público (cinta incluida)
    private static final double LOADING_ZONE_CENTER_Y = 36.0;

    private ArcChasis chasis;
    private ArcPoint odometry;
    private ArcFollower follower;

    @Override
    public void runOpMode()
    {
        // ----- Hardware -----
        DcMotorEx FL = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx FR = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx BL = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx BR = hardwareMap.get(DcMotorEx.class, "BR");
        VoltageSensor voltage = hardwareMap.voltageSensor.iterator().next();
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        chasis = new ArcChasis(FL, FR, BL, BR, voltage);
        odometry = new ArcPoint(pinpoint);   // hace resetPosAndIMU()
        follower = new ArcFollower(chasis);

        // ----- Ruta (pose del lado ROJO, en pulgadas y grados) -----
        // Inclinado START_HEADING_DEG, con una esquina tocando la pared de la alianza (x = -72),
        // justo debajo del LOADING ZONE (lado del público / del HIVE).
        // No puede empezar dentro del LOADING ZONE (G304): el borde superior del robot queda 2 in
        // debajo de la cinta (y = 24). Del lado de la pared trasera no cabe a 45°: solo hay 25 in.
        double h  = START_HEADING_DEG;
        double hr = Math.toRadians(h);
        double startX = -FIELD_HALF + halfExtentX(h);
        double startY = LOADING_ZONE_BOTTOM_Y - 2.0 - halfExtentY(h);

        ArcPose start = field(startX, startY, h);
        // 12 in hacia adelante (en diagonal): ya no toca la pared -> LEAVE
        ArcPose leave = field(startX + 12 * Math.cos(hr), startY + 12 * Math.sin(hr), h);
        // Gira a 90° (mirando a la pared trasera) mientras entra al LOADING ZONE:
        // el lado izquierdo queda a 1 in de la pared, ~10 in dentro de la zona (11 in de fondo)
        ArcPose park  = field(-FIELD_HALF + ROBOT_HALF_WIDTH + 1.0, LOADING_ZONE_CENTER_Y, 90);

        ArcPose[] path = {leave, park};
        String[] names = {"LEAVE", "PARK"};

        // Esperar a que el Pinpoint termine de recalibrar la IMU y fijar la pose inicial
        sleep(300);
        odometry.setPose(start);

        while (opModeInInit())
        {
            odometry.update();
            telemetry.addData("Alianza", isRed() ? "ROJA" : "AZUL");
            telemetry.addLine("Robot inclinado " + START_HEADING_DEG + "°, una esquina tocando la pared de la alianza,");
            telemetry.addLine("justo DEBAJO del LOADING ZONE (lado del HIVE), 2 in fuera de la cinta.");
            telemetry.addData("Pose (in)", fmt(odometry.getPose()));
            telemetry.update();
        }

        if (isStopRequested()) return;

        ElapsedTime auto = new ElapsedTime();
        sleep((long) (START_DELAY_S * 1000));

        for (int i = 0; i < path.length && opModeIsActive(); i++)
        {
            goTo(path[i], names[i], auto);
        }

        chasis.stop();
        while (opModeIsActive())
        {
            odometry.update();
            telemetry.addData("Estado", "TERMINADO en %.1f s", auto.seconds());
            telemetry.addData("Pose (in)", fmt(odometry.getPose()));
            telemetry.update();
        }
    }

    /** Conduce hasta la pose objetivo, o hasta agotar el tiempo del tramo. */
    private void goTo(ArcPose target, String name, ElapsedTime auto)
    {
        ElapsedTime segment = new ElapsedTime();
        while (opModeIsActive() && segment.seconds() < SEGMENT_TIMEOUT_S)
        {
            odometry.update();
            ArcPose pose = odometry.getPose();
            if (!follower.isBusy(pose, target)) break;

            follower.update(pose, target);

            telemetry.addData("Tramo", name);
            telemetry.addData("Tiempo AUTO", "%.1f s", auto.seconds());
            telemetry.addData("Pose (in)", fmt(pose));
            telemetry.addData("Objetivo (in)", fmt(target));
            telemetry.update();
        }
        chasis.stop();
    }

    /** Mitad de lo que ocupa el robot sobre el eje X del campo cuando está girado headingDeg. */
    private static double halfExtentX(double headingDeg)
    {
        double h = Math.toRadians(headingDeg);
        return ROBOT_HALF_LENGTH * Math.abs(Math.cos(h)) + ROBOT_HALF_WIDTH * Math.abs(Math.sin(h));
    }

    /** Mitad de lo que ocupa el robot sobre el eje Y del campo cuando está girado headingDeg. */
    private static double halfExtentY(double headingDeg)
    {
        double h = Math.toRadians(headingDeg);
        return ROBOT_HALF_LENGTH * Math.abs(Math.sin(h)) + ROBOT_HALF_WIDTH * Math.abs(Math.cos(h));
    }

    /**
     * Crea una pose del campo a partir de coordenadas del lado ROJO en pulgadas/grados,
     * espejándola para AZUL, y la convierte a mm/radianes (unidades del ArcPlanner).
     */
    private ArcPose field(double xIn, double yIn, double headingDeg)
    {
        if (!isRed())
        {
            xIn = -xIn;
            yIn = -yIn;
            headingDeg += 180;
        }
        return new ArcPose(xIn * 25.4, yIn * 25.4, Math.toRadians(headingDeg));
    }

    private static String fmt(ArcPose p)
    {
        return String.format("X %.1f  Y %.1f  H %.0f°", p.x / 25.4, p.y / 25.4, p.getHeadingDegrees());
    }
}
