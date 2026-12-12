package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPose;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcPoint;
import org.firstinspires.ftc.teamcode.ArcPlanner.Path.ArcFollower;

/**
 * Base de todos los autónomos BIOBUZZ 2026-2027. Cada OpMode solo elige la alianza (isRed)
 * y la rutina (routine):
 *
 *   LOADING_PARK : inclinado 45° junto al LOADING ZONE -> LEAVE -> PARK.               (3 + 5 = 8 pts)
 *   LOADING_TIP  : inclinado 45° junto al LOADING ZONE -> LANZA 4 POLLEN al CELL -> PARK. (20 + 3 + 5)
 *   GARDEN_TIP   : inclinado 45° junto al GARDEN       -> LANZA 4 POLLEN al CELL -> PARK. (20 + 3 + 5)
 *
 * HIVE TIP (20 pts en AUTO): solo se logra LANZANDO al CELL que mira hacia arriba (manual 10.5.1, G417).
 * Al inicio del partido el CELL rojo que mira hacia arriba es el del lado del PÚBLICO (Figura 10-2).
 *
 * Sistema de coordenadas del campo (pulgadas, campo de 144 x 144 in, origen en el centro):
 *   +X = hacia la pared AZUL (a la derecha visto desde el público)
 *   +Y = hacia la pared trasera (lejos del público)
 *   heading 0° = mirando a +X, positivo = antihorario
 * Campo: 144 x 144 in, 36 baldosas de 24 in. Las posiciones se escriben con las baldosas oficiales
 * del manual (sección 9.4): columnas A..F (izquierda a derecha desde el público), filas 1..6
 * (del público a la pared trasera). Rojo = columnas A-C, azul = columnas D-F.
 * Rojo: pared de alianza en x = -72, LOADING ZONE de 23 x 11 in pegada a x = -72, entre y = 24 y y = 47.
 *       GARDEN de 23 x 2 in en la pared del público, esquina (-72, -72).
 *       FLOWER en la pared de la alianza en y ≈ -24 (posición aproximada, Figura 9-2).
 *       HIVE en el centro: marco de 49.5 x 39 in; HIVE rojo del lado x < 0, CELLS a 18.8 in uno del otro.
 * Azul: todo rotado 180° (x -> -x, y -> -y, heading + 180°).
 *
 * Medidas: FTC Competition Manual BIOBUZZ TU13, secciones 9.2, 9.3, 9.6, 10.3.1, 10.5 y Figuras 9-2 y 10-2.
 */
public abstract class BioBuzzAutoBase extends LinearOpMode
{
    public enum Routine { LOADING_PARK, LOADING_TIP, GARDEN_TIP }

    protected abstract boolean isRed();

    protected abstract Routine routine();

    // ===== Medidas del robot (pulgadas): MÍDELAS en tu robot real =====
    // Mitad del largo (adelante-atrás) y mitad del ancho (izquierda-derecha) del chasis.
    public static double ROBOT_HALF_LENGTH = 9.0;
    public static double ROBOT_HALF_WIDTH  = 9.0;

    // Inclinación inicial (0° = mirando al HIVE de frente, positivo = antihorario)
    public static double START_HEADING_DEG = 45.0;

    // Segundos de espera al inicio (por si el compañero de alianza necesita pasar primero)
    public static double START_DELAY_S = 0.0;

    // Tiempo máximo por tramo, para que un tramo trabado no se coma todo el AUTO
    public static double SEGMENT_TIMEOUT_S = 4.0;

    // ===== Lanzador (mismos motores que en Codigo) =====
    // Hacia dónde sale el POLLEN respecto al frente del robot (0 = por el frente, 180 = por atrás).
    public static double SHOOTER_FACING_DEG = 0.0;
    public static double SHOOTER_POWER = 0.5;     // igual que en TeleOp; súbelo si no llega al CELL
    public static double SHOOTER_SPINUP_S = 1.2;  // tiempo para que el lanzador tome velocidad
    public static double FEED_POWER = 0.5;        // potencia del intake para empujar cada POLLEN
    public static double FEED_ON_S = 0.35;        // tiempo que el intake empuja cada POLLEN
    public static double FEED_GAP_S = 0.45;       // pausa entre POLLEN para que el lanzador recupere
    public static int    PRELOAD_COUNT = 4;       // el robot empieza con 4 POLLEN (manual 10.3.4)

    // ===== Lógica del campo: baldosas oficiales (manual sección 9.4, Figura 9-5) =====
    // Visto desde el público: columnas A..F de izquierda a derecha, filas 1..6 desde el público
    // hacia la pared trasera. Cada baldosa mide 24 in. Rojo usa las columnas A, B, C (G304.A).
    private static final double FIELD_HALF = 72.0;
    private static final double TILE = 24.0;

    // ===== Elementos del campo en baldosas, lado ROJO =====
    // LOADING ZONE: baldosa A5, pegada a la pared; su ancho lo marcan las costuras 4/5 y 5/6.
    private static final double LOADING_ZONE_BOTTOM_Y = seamY(4);     // y = 24
    private static final double LOADING_ZONE_CENTER_Y = rowCenter(5); // y = 36
    // GARDEN: baldosa A1, sobre la pared del público. FLOWER de la pared roja: costura 2/3 (y ≈ -24).
    private static final double GARDEN_START_Y = seamY(1);            // costura 1/2, y = -48
    // CELL rojo que mira hacia arriba al inicio: baldosa C3 (lado del público del HIVE rojo).
    // Aproximado (±2 in) leído de la Figura 10-2: AJÚSTALO midiendo en el campo.
    public static double CELL_X = -13.0;
    public static double CELL_Y = -9.4;

    private static final double NOMINAL_VOLTAGE = 12.0;

    private ArcChasis chasis;
    private ArcPoint odometry;
    private ArcFollower follower;
    private DcMotorEx shooter, intake;
    private VoltageSensor voltage;

    @Override
    public void runOpMode()
    {
        // ----- Hardware -----
        DcMotorEx FL = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx FR = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx BL = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx BR = hardwareMap.get(DcMotorEx.class, "BR");
        voltage = hardwareMap.voltageSensor.iterator().next();
        GoBildaPinpointDriver pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        chasis = new ArcChasis(FL, FR, BL, BR, voltage);
        odometry = new ArcPoint(pinpoint);   // hace resetPosAndIMU()
        follower = new ArcFollower(chasis);

        if (routine() != Routine.LOADING_PARK)
        {
            shooter = hardwareMap.get(DcMotorEx.class, "shooter");
            intake  = hardwareMap.get(DcMotorEx.class, "intake");
            shooter.setDirection(DcMotorSimple.Direction.REVERSE);   // igual que en Codigo
        }

        // ----- Poses comunes (lado ROJO, pulgadas y grados) -----
        double h  = START_HEADING_DEG;
        double hr = Math.toRadians(h);
        double startX = -FIELD_HALF + halfExtentX(h);   // la esquina toca la pared de la alianza

        // PARK en la baldosa A5 (LOADING ZONE): mirando a la pared trasera, lado izquierdo a 1 in
        // de la pared, ~10 in dentro de la zona (11 in de fondo)
        ArcPose park = field(-FIELD_HALF + ROBOT_HALF_WIDTH + 1.0, LOADING_ZONE_CENTER_Y, 90);

        ArcPose start;
        ArcPose launch = null;     // null = esta rutina no lanza
        ArcPose[] before;          // tramos antes de lanzar
        String[] beforeNames;

        switch (routine())
        {
            case LOADING_TIP:
            {
                // Inicio: baldosa A4, justo DEBAJO del LOADING ZONE (A5), borde superior 2 in
                // por debajo de la costura 4/5 (G304.E: no puede empezar dentro de la zona)
                double startY = LOADING_ZONE_BOTTOM_Y - 2.0 - halfExtentY(h);
                start  = field(startX, startY, h);
                // Lanza desde la costura A/B (x = -48), a la altura del CELL: mira directo al HIVE, ~35 in
                launch = aimedAtCell(seamX('A'), CELL_Y);
                before = new ArcPose[]{launch};
                beforeNames = new String[]{"A LANZAR"};
                break;
            }
            case GARDEN_TIP:
            {
                // Inicio: columna A sobre la costura 1/2, justo arriba del GARDEN (A1);
                // a 45° ya casi apunta al CELL
                start  = field(startX, GARDEN_START_Y, h);
                // Lanza en diagonal desde la baldosa B2 (6 in hacia la pared y 6 in hacia atrás del centro),
                // ~36 in del CELL, lejos del FLOWER de la costura 2/3 y ~5 in del marco del HIVE
                launch = aimedAtCell(colCenter('B') - 6.0, rowCenter(2) + 6.0);
                before = new ArcPose[]{launch};
                beforeNames = new String[]{"A LANZAR"};
                break;
            }
            default:   // LOADING_PARK
            {
                double startY = LOADING_ZONE_BOTTOM_Y - 2.0 - halfExtentY(h);
                start = field(startX, startY, h);
                // 12 in hacia adelante (en diagonal): ya no toca la pared -> LEAVE
                ArcPose leave = field(startX + 12 * Math.cos(hr), startY + 12 * Math.sin(hr), h);
                before = new ArcPose[]{leave};
                beforeNames = new String[]{"LEAVE"};
                break;
            }
        }

        // Esperar a que el Pinpoint termine de recalibrar la IMU y fijar la pose inicial
        sleep(300);
        odometry.setPose(start);

        while (opModeInInit())
        {
            odometry.update();
            telemetry.addData("Alianza", isRed() ? "ROJA" : "AZUL");
            telemetry.addData("Rutina", routine());
            if (routine() == Routine.GARDEN_TIP)
            {
                telemetry.addLine("Robot inclinado " + START_HEADING_DEG + "°, una esquina tocando la pared de la alianza,");
                telemetry.addLine("columna " + (isRed() ? "A" : "F") + " sobre la costura " + (isRed() ? "1/2" : "5/6")
                        + ", sin tocar el POLLEN del GARDEN ni el FLOWER.");
            }
            else
            {
                telemetry.addLine("Robot inclinado " + START_HEADING_DEG + "°, una esquina tocando la pared de la alianza,");
                telemetry.addLine("baldosa " + (isRed() ? "A4" : "F3") + ", justo al lado del LOADING ZONE ("
                        + (isRed() ? "A5" : "F2") + "), 2 in fuera de la cinta.");
            }
            if (launch != null) telemetry.addLine("Con 4 POLLEN cargados para lanzar al CELL.");
            telemetry.addData("Pose (in)", fmt(odometry.getPose()));
            telemetry.update();
        }

        if (isStopRequested()) return;

        ElapsedTime auto = new ElapsedTime();
        sleep((long) (START_DELAY_S * 1000));

        // El lanzador acelera mientras el robot va a la posición de lanzamiento
        ElapsedTime spin = new ElapsedTime();
        if (launch != null) shooter.setPower(voltageComp(SHOOTER_POWER));

        for (int i = 0; i < before.length && opModeIsActive(); i++)
        {
            goTo(before[i], beforeNames[i], auto);
        }

        if (launch != null && opModeIsActive())
        {
            shootPreloads(launch, spin, auto);
        }

        if (opModeIsActive()) goTo(park, "PARK", auto);

        chasis.stop();
        while (opModeIsActive())
        {
            odometry.update();
            telemetry.addData("Estado", "TERMINADO en %.1f s", auto.seconds());
            telemetry.addData("Pose (in)", fmt(odometry.getPose()));
            telemetry.update();
        }
    }

    /**
     * Lanza los POLLEN pre-cargados uno por uno, manteniendo el robot en la pose de lanzamiento.
     * Primero espera a que el lanzador termine de acelerar.
     */
    private void shootPreloads(ArcPose launch, ElapsedTime spin, ElapsedTime auto)
    {
        holdFor(launch, Math.max(0, SHOOTER_SPINUP_S - spin.seconds()), "ACELERANDO", auto);

        for (int i = 0; i < PRELOAD_COUNT && opModeIsActive(); i++)
        {
            shooter.setPower(voltageComp(SHOOTER_POWER));
            intake.setPower(FEED_POWER);
            holdFor(launch, FEED_ON_S, "LANZANDO " + (i + 1) + "/" + PRELOAD_COUNT, auto);
            intake.setPower(0);
            holdFor(launch, FEED_GAP_S, "RECUPERANDO", auto);
        }

        shooter.setPower(0);
        intake.setPower(0);
    }

    /** Mantiene el robot en la pose dada durante 'seconds' (resiste empujones mientras lanza). */
    private void holdFor(ArcPose target, double seconds, String name, ElapsedTime auto)
    {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < seconds)
        {
            odometry.update();
            ArcPose pose = odometry.getPose();
            if (follower.isBusy(pose, target)) follower.update(pose, target);
            else chasis.stop();

            telemetry.addData("Tramo", name);
            telemetry.addData("Tiempo AUTO", "%.1f s", auto.seconds());
            telemetry.addData("Pose (in)", fmt(pose));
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

    /**
     * Pose de lanzamiento en (xIn, yIn) del lado ROJO, con el robot girado para que
     * el lanzador apunte al centro del CELL que mira hacia arriba.
     */
    private ArcPose aimedAtCell(double xIn, double yIn)
    {
        double aim = Math.toDegrees(Math.atan2(CELL_Y - yIn, CELL_X - xIn));
        return field(xIn, yIn, aim - SHOOTER_FACING_DEG);
    }

    private double voltageComp(double power)
    {
        double v = voltage.getVoltage();
        if (v < 1.0) return power;
        return Math.min(1.0, power * (NOMINAL_VOLTAGE / v));
    }

    // ----- Baldosas del campo (lado ROJO, pulgadas) -----

    /** Centro X de una columna: 'A' = -60 ... 'F' = 60. */
    private static double colCenter(char col) { return -FIELD_HALF + TILE * (col - 'A') + TILE / 2; }

    /** Centro Y de una fila: 1 = -60 (público) ... 6 = 60 (pared trasera). */
    private static double rowCenter(int row) { return -FIELD_HALF + TILE * (row - 1) + TILE / 2; }

    /** X de la costura a la derecha de una columna: seamX('A') = -48 (costura A/B). */
    private static double seamX(char col) { return -FIELD_HALF + TILE * (col - 'A' + 1); }

    /** Y de la costura arriba de una fila: seamY(4) = 24 (costura 4/5). */
    private static double seamY(int row) { return -FIELD_HALF + TILE * row; }

    /** Nombre de la baldosa donde está una pose real del campo (por ejemplo "A5"), para telemetría. */
    private static String tileOf(ArcPose p)
    {
        int col = (int) Math.floor((p.x / 25.4 + FIELD_HALF) / TILE);
        int row = (int) Math.floor((p.y / 25.4 + FIELD_HALF) / TILE);
        col = Math.max(0, Math.min(5, col));
        row = Math.max(0, Math.min(5, row));
        return "" + (char) ('A' + col) + (row + 1);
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
        return String.format("%s  X %.1f  Y %.1f  H %.0f°", tileOf(p), p.x / 25.4, p.y / 25.4, p.getHeadingDegrees());
    }
}
