package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Core.ArcPose;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;
import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcPoint;
import org.firstinspires.ftc.teamcode.ArcPlanner.Path.ArcFollower;

import java.util.function.BooleanSupplier;

/**
 * Base de todos los autónomos BIOBUZZ 2026-2027. Cada OpMode solo elige la alianza (isRed)
 * y la rutina (routine):
 *
 *   LOADING_PARK : inclinado 45° junto al LOADING ZONE -> LEAVE -> PARK.               (3 + 5 = 8 pts)
 *   LOADING_TIP  : recto (90°) junto al LOADING ZONE   -> LANZA 4 POLLEN al CELL -> PARK. (20 + 3 + 5)
 *   GARDEN_TIP   : recto (90°) junto al GARDEN         -> LANZA 4 POLLEN al CELL -> PARK. (20 + 3 + 5)
 *   C1_TIP       : baldosa C1 contra la pared del público, de frente a la abertura del CELL
 *                  -> avanza a C2 -> LANZA (TIP 1) -> recoge los 4 POLLEN del GARDEN
 *                  -> sube por la columna B -> LANZA desde C5 al otro CELL (TIP 2) -> PARK. (20 + 20 + 3 + 5 = 48)
 *   B6_TIP       : baldosa B6, recto (90°), el frente contra la pared trasera
 *                  -> baja por la columna B -> LANZA desde C2 -> PARK.                  (20 + 3 + 5)
 * (Azul: C1 -> D6 y B6 -> E1, por la rotación de 180°.)
 * Todas las rutinas TIP empiezan, lanzan y estacionan a 90°: el robot nunca gira, solo avanza o se desliza.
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
    public enum Routine { LOADING_PARK, LOADING_TIP, GARDEN_TIP, C1_TIP, B6_TIP }

    protected abstract boolean isRed();

    protected abstract Routine routine();

    // ===== Medidas del robot (pulgadas): MÍDELAS en tu robot real =====
    // Mitad del largo (adelante-atrás) y mitad del ancho (izquierda-derecha) del chasis.
    public static double ROBOT_HALF_LENGTH = 9.0;
    public static double ROBOT_HALF_WIDTH  = 9.0;

    // Inclinación inicial (0° = mirando al HIVE de frente, positivo = antihorario)
    // Inclinación inicial de LOADING_PARK (0° = mirando al HIVE de frente, positivo = antihorario)
    public static double START_HEADING_DEG = 45.0;

    // Heading inicial de las rutinas TIP: 90° = mirando a la pared trasera, el mismo heading con el que
    // lanzan desde C2 y estacionan en A5. Así el robot NUNCA gira en toda la rutina: solo avanza o se
    // desliza (mecanum). Es más rápido y la odometría acumula menos error de ángulo.
    public static double TIP_START_HEADING_DEG = 90.0;

    // Segundos de espera al inicio (por si el compañero de alianza necesita pasar primero)
    public static double START_DELAY_S = 0.0;

    // Tiempo máximo por tramo, para que un tramo trabado no se coma todo el AUTO
    public static double SEGMENT_TIMEOUT_S = 5.0;

    // ===== Lanzador (mismos motores que en Codigo) =====
    // Hacia dónde sale el POLLEN respecto al frente del robot (0 = por el frente, 180 = por atrás).
    public static double SHOOTER_FACING_DEG = 0.0;

    // Control por VELOCIDAD con el encoder del lanzador: la rueda gira igual con batería llena o baja,
    // así cada POLLEN sale con la misma fuerza. Si el lanzador no tiene encoder, pon false.
    public static boolean SHOOTER_USE_VELOCITY = true;
    public static double SHOOTER_TICKS_PER_REV = 28.0;   // motor goBILDA sin reducción (ajústalo a tu motor)
    public static double SHOOTER_RPM = 3000;             // ~ lo que da 0.5 de potencia en un motor de 6000 rpm
    public static double SHOOTER_RPM_TOLERANCE = 120;    // solo dispara dentro de ±tolerancia
    public static double SHOOTER_READY_TIMEOUT_S = 1.5;  // si no llega a la velocidad, dispara igual

    // Solo si SHOOTER_USE_VELOCITY = false (control por potencia y tiempos fijos)
    public static double SHOOTER_POWER = 0.5;            // igual que en TeleOp
    public static double SHOOTER_SPINUP_S = 1.2;         // tiempo para acelerar antes del primer POLLEN
    public static double SHOOTER_RECOVER_S = 0.45;       // pausa entre POLLEN

    public static double FEED_POWER = 0.5;        // potencia del intake para empujar cada POLLEN
    public static double FEED_MAX_S = 0.35;       // tiempo máximo empujando un POLLEN
    public static double FEED_GAP_MIN_S = 0.15;   // pausa mínima entre POLLEN
    public static int    PRELOAD_COUNT = 4;       // el robot empieza con 4 POLLEN (manual 10.3.4)

    // Distancia horizontal (in) desde la abertura del CELL hasta el centro del robot al lanzar.
    // 24 in deja el robot en la baldosa C2, justo enfrente de la abertura.
    public static double LAUNCH_DISTANCE_IN = 24.0;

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
    // HIVE (manual 9.6, Figuras 9-9 y 9-10): los ejes del HIVE rojo y el azul están a 25.5 in uno del
    // otro; cada HIVE mide 42.91 in de punta a punta y se inclina 30°. La ABERTURA de cada CELL mira
    // hacia afuera a lo largo del HIVE, no hacia los lados: disparar al costado pega en el panel (G417).
    // El CELL rojo que mira hacia arriba al inicio es el del lado del PÚBLICO (Figura 10-2), así que su
    // abertura mira hacia el público y hacia arriba, entre 53.5 y 65.6 in sobre el piso.
    //   x = -25.5 / 2 = -12.75      y = -(42.91 / 2) · cos 30° = -18.6     (baldosa C3)
    public static double CELL_X = -12.75;
    public static double CELL_OPENING_Y = -18.6;
    // Abertura del OTRO CELL del HIVE rojo (lado de la pared trasera). Mira hacia arriba después del
    // primer TIP. El HIVE es simétrico respecto a su pivote, así que está en y = +18.6, mirando a la pared trasera.
    public static double CELL2_OPENING_Y = 18.6;

    // ---- Recolección del GARDEN (solo C1_TIP, para el segundo TIP) ----
    public static double INTAKE_COLLECT_POWER = 0.5;   // igual que el intake de Codigo
    public static double COLLECT_MAX_POWER    = 0.35;  // velocidad máxima mientras barre el GARDEN
    public static double COLLECT_SETTLE_S     = 0.4;   // intake encendido un poco más al terminar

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
            if (SHOOTER_USE_VELOCITY)
            {
                shooter.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
                shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            }
        }

        // ----- Poses comunes (lado ROJO, pulgadas y grados) -----
        double h  = START_HEADING_DEG;
        double hr = Math.toRadians(h);
        double startX = -FIELD_HALF + halfExtentX(h);   // la esquina toca la pared de la alianza

        // PARK en la baldosa A5 (LOADING ZONE): mirando a la pared trasera, lado izquierdo a 1 in
        // de la pared, ~10 in dentro de la zona (11 in de fondo)
        ArcPose park = field(-FIELD_HALF + ROBOT_HALF_WIDTH + 1.0, LOADING_ZONE_CENTER_Y, 90);

        // LANZAMIENTO: en línea con el eje del HIVE rojo, LAUNCH_DISTANCE_IN delante de la abertura
        // (baldosa C2), mirando hacia la pared trasera: el POLLEN entra de frente por la abertura.
        ArcPose launchPose = aimedAtCell(CELL_X, CELL_OPENING_Y - LAUNCH_DISTANCE_IN);
        // Carril seguro en la baldosa B2, para rodear el marco del HIVE (esquina en x = -24.7, y = -19.5)
        ArcPose laneB2 = field(colCenter('B') - 4.0, rowCenter(2), 90);

        ArcPose start;
        ArcPose launch = null;     // null = esta rutina no lanza
        ArcPose[] before;          // tramos antes de lanzar
        String[] beforeNames;
        ArcPose[] after;           // tramos después de lanzar, antes del PARK
        String[] afterNames;
        // Segundo TIP (solo C1_TIP): recoger del GARDEN y lanzar al otro CELL
        ArcPose[] collect = null;
        String[] collectNames = null;
        ArcPose launch2 = null;
        ArcPose[] before2 = null;
        String[] before2Names = null;

        switch (routine())
        {
            case LOADING_TIP:
            {
                // Inicio: baldosa A4, RECTO a TIP_START_HEADING_DEG (90°), costado contra la pared de la
                // alianza, borde superior 2 in por debajo de la costura 4/5 (G304.E: no puede empezar
                // dentro del LOADING ZONE). Sin giros en toda la rutina.
                double th = TIP_START_HEADING_DEG;
                start  = field(-FIELD_HALF + halfExtentX(th), LOADING_ZONE_BOTTOM_Y - 2.0 - halfExtentY(th), th);
                launch = launchPose;
                // Baja por B2 para no cruzar el marco del HIVE, lanza en C2 y regresa por B2
                before = new ArcPose[]{laneB2, launch};
                beforeNames = new String[]{"CARRIL B2", "A LANZAR"};
                after  = new ArcPose[]{laneB2};
                afterNames = new String[]{"CARRIL B2"};
                break;
            }
            case GARDEN_TIP:
            {
                // Inicio: columna A sobre la costura 1/2, justo arriba del GARDEN (A1), RECTO a
                // TIP_START_HEADING_DEG (90°), costado contra la pared de la alianza. Se desliza por la
                // fila 2 hasta C2 sin girar, lejos del marco del HIVE y del FLOWER (costura 2/3).
                double th = TIP_START_HEADING_DEG;
                start  = field(-FIELD_HALF + halfExtentX(th), GARDEN_START_Y, th);
                launch = launchPose;
                before = new ArcPose[]{launch};
                beforeNames = new String[]{"A LANZAR"};
                after  = new ArcPose[]{laneB2};
                afterNames = new String[]{"CARRIL B2"};
                break;
            }
            case C1_TIP:
            {
                // Inicio: baldosa C1, parte trasera contra la pared del público (y = -72), en línea con el
                // eje del HIVE rojo y mirando a la pared trasera: ya apunta de frente a la abertura del CELL.
                // Columna C (x de -24 a 0), lejos del GARDEN (A1) y del FLOWER de la pared del público (costura D/E).
                start  = field(CELL_X, -FIELD_HALF + ROBOT_HALF_LENGTH, 90);
                launch = launchPose;   // avanza derecho hasta C2: PRIMER TIP
                before = new ArcPose[]{launch};
                beforeNames = new String[]{"A LANZAR 1"};

                // SEGUNDO TIP. Después del primero, el otro CELL del HIVE rojo queda hacia arriba
                // (abertura en y = +18.6, mirando a la pared trasera). Se recogen los 4 POLLEN del GARDEN
                // (A1, en línea contra la pared del público desde la esquina x = -72) y se lanzan desde C5.
                // Todo el segundo tramo va a -90° (mirando a la pared del público): un solo giro de 180°.
                double gy = -FIELD_HALF + ROBOT_HALF_LENGTH + 0.5;                  // frente a 0.5 in de la pared
                after  = new ArcPose[]{field(-46, -58, -90)};                       // gira y se acerca al GARDEN
                afterNames = new String[]{"AL GARDEN"};
                collect = new ArcPose[]{field(-46, gy, -90),                        // frente sobre el GARDEN
                                        field(-FIELD_HALF + ROBOT_HALF_WIDTH + 0.5, gy, -90)}; // barre hacia la esquina
                collectNames = new String[]{"ENTRANDO AL GARDEN", "RECOGIENDO POLLEN"};
                launch2 = aimedAtCell(CELL_X, CELL2_OPENING_Y + LAUNCH_DISTANCE_IN, CELL2_OPENING_Y);   // baldosa C5
                before2 = new ArcPose[]{field(colCenter('B') - 4.0, rowCenter(2), -90),  // carril B2
                                        field(colCenter('B') - 4.0, launch2Y(), -90),    // sube por la columna B hasta B5
                                        launch2};
                before2Names = new String[]{"CARRIL B2", "CARRIL B5", "A LANZAR 2"};
                // PARK en A5 sin girar (sigue a -90°), justo al lado de C5
                park = field(-FIELD_HALF + ROBOT_HALF_WIDTH + 1.0, LOADING_ZONE_CENTER_Y, -90);
                break;
            }
            case B6_TIP:
            {
                // Inicio: baldosa B6, RECTO a TIP_START_HEADING_DEG (90°): el frente toca la pared trasera
                // (y = 72) y baja en reversa por la columna B sin girar. Centrado 6 in hacia la pared de la
                // alianza desde el centro de B6, para quedar lejos del FLOWER de la pared trasera (costura B/C).
                double bh = TIP_START_HEADING_DEG;
                double bx = colCenter('B') - 6.0;
                start  = field(bx, FIELD_HALF - halfExtentY(bh), bh);
                launch = launchPose;
                // Baja por la columna B (lejos del marco del HIVE), entra a C2, lanza y regresa por B2
                before = new ArcPose[]{laneB2, launch};
                beforeNames = new String[]{"CARRIL B2", "A LANZAR"};
                after  = new ArcPose[]{laneB2};
                afterNames = new String[]{"CARRIL B2"};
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
                after  = new ArcPose[]{};
                afterNames = new String[]{};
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
            if (routine() == Routine.C1_TIP)
            {
                telemetry.addLine("Robot RECTO en la baldosa " + (isRed() ? "C1" : "D6") + ", parte trasera contra la pared "
                        + (isRed() ? "del público" : "trasera") + ",");
                telemetry.addLine("centrado frente al HIVE " + (isRed() ? "rojo" : "azul") + " y mirando hacia él.");
                telemetry.addLine("2 TIPS: lanza en " + (isRed() ? "C2" : "D5") + ", recoge el POLLEN del GARDEN y lanza en "
                        + (isRed() ? "C5" : "D2") + ". Deja libre el GARDEN para este robot.");
            }
            else if (routine() == Routine.B6_TIP)
            {
                telemetry.addLine("Robot RECTO en la baldosa " + (isRed() ? "B6" : "E1") + ", el FRENTE contra la pared "
                        + (isRed() ? "trasera" : "del público") + ",");
                telemetry.addLine("6 in hacia la pared de la alianza desde el centro de la baldosa, sin tocar el FLOWER.");
            }
            else if (routine() == Routine.GARDEN_TIP)
            {
                telemetry.addLine("Robot RECTO mirando a la pared " + (isRed() ? "trasera" : "del público")
                        + ", costado contra la pared de la alianza,");
                telemetry.addLine("columna " + (isRed() ? "A" : "F") + " sobre la costura " + (isRed() ? "1/2" : "5/6")
                        + ", sin tocar el POLLEN del GARDEN ni el FLOWER.");
            }
            else
            {
                if (routine() == Routine.LOADING_TIP)
                    telemetry.addLine("Robot RECTO mirando a la pared " + (isRed() ? "trasera" : "del público")
                            + ", costado contra la pared de la alianza,");
                else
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
        if (launch != null) shooterOn();

        for (int i = 0; i < before.length && opModeIsActive(); i++)
        {
            goTo(before[i], beforeNames[i], auto);
        }

        if (launch != null && opModeIsActive())
        {
            shootPreloads(launch, spin, auto);
        }

        for (int i = 0; i < after.length && opModeIsActive(); i++)
        {
            goTo(after[i], afterNames[i], auto);
        }

        // ----- Segundo TIP: recoger 4 POLLEN del GARDEN y lanzarlos al otro CELL -----
        if (collect != null && launch2 != null && opModeIsActive())
        {
            intake.setPower(INTAKE_COLLECT_POWER);
            follower.setMaxPower(COLLECT_MAX_POWER);   // despacio para no empujar el POLLEN
            for (int i = 0; i < collect.length && opModeIsActive(); i++)
            {
                goTo(collect[i], collectNames[i], auto);
            }
            follower.setMaxPower(0.8);
            holdUntil(collect[collect.length - 1], COLLECT_SETTLE_S, "RECOGIENDO POLLEN", auto, () -> false);
            intake.setPower(0);

            ElapsedTime spin2 = new ElapsedTime();
            shooterOn();   // acelera mientras va a C5
            for (int i = 0; i < before2.length && opModeIsActive(); i++)
            {
                goTo(before2[i], before2Names[i], auto);
            }
            if (opModeIsActive()) shootPreloads(launch2, spin2, auto);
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
        // 1) Esperar a que el lanzador llegue a su velocidad (ya venía acelerando durante el camino)
        if (SHOOTER_USE_VELOCITY)
            holdUntil(launch, SHOOTER_READY_TIMEOUT_S, "ACELERANDO", auto, this::shooterReady);
        else
            holdUntil(launch, Math.max(0, SHOOTER_SPINUP_S - spin.seconds()), "ACELERANDO", auto, () -> false);

        for (int i = 0; i < PRELOAD_COUNT && opModeIsActive(); i++)
        {
            String name = "LANZANDO " + (i + 1) + "/" + PRELOAD_COUNT;

            // 2) Empujar UN POLLEN. Con encoder: se deja de empujar en cuanto la rueda baja de
            //    velocidad (el POLLEN ya pasó), así el siguiente no sale pegado y más débil.
            intake.setPower(FEED_POWER);
            holdUntil(launch, FEED_MAX_S, name, auto,
                    () -> SHOOTER_USE_VELOCITY && shooterRpm() < SHOOTER_RPM - 2 * SHOOTER_RPM_TOLERANCE);
            intake.setPower(0);

            // 3) Pausa mínima y esperar a que la rueda recupere la velocidad antes del siguiente
            holdUntil(launch, FEED_GAP_MIN_S, "RECUPERANDO", auto, () -> false);
            if (SHOOTER_USE_VELOCITY)
                holdUntil(launch, SHOOTER_READY_TIMEOUT_S, "RECUPERANDO", auto, this::shooterReady);
            else
                holdUntil(launch, SHOOTER_RECOVER_S, "RECUPERANDO", auto, () -> false);
        }

        shooter.setPower(0);
        intake.setPower(0);
    }

    /** Enciende el lanzador: por velocidad (encoder) o por potencia compensada por voltaje. */
    private void shooterOn()
    {
        if (SHOOTER_USE_VELOCITY)
            shooter.setVelocity(SHOOTER_RPM / 60.0 * SHOOTER_TICKS_PER_REV);   // ticks por segundo
        else
            shooter.setPower(voltageComp(SHOOTER_POWER));
    }

    private double shooterRpm()
    {
        return shooter.getVelocity() / SHOOTER_TICKS_PER_REV * 60.0;
    }

    private boolean shooterReady()
    {
        return Math.abs(shooterRpm() - SHOOTER_RPM) < SHOOTER_RPM_TOLERANCE;
    }

    /**
     * Mantiene el robot en la pose dada (resiste empujones mientras lanza) hasta que 'done'
     * sea verdadero o pasen 'maxSeconds'.
     */
    private void holdUntil(ArcPose target, double maxSeconds, String name, ElapsedTime auto, BooleanSupplier done)
    {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxSeconds && !done.getAsBoolean())
        {
            odometry.update();
            ArcPose pose = odometry.getPose();
            if (follower.isBusy(pose, target)) follower.update(pose, target);
            else chasis.stop();

            telemetry.addData("Tramo", name);
            telemetry.addData("Tiempo AUTO", "%.1f s", auto.seconds());
            telemetry.addData("Lanzador", "%.0f / %.0f rpm", shooterRpm(), SHOOTER_RPM);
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
        return aimedAtCell(xIn, yIn, CELL_OPENING_Y);
    }

    /** Igual, pero apuntando a la abertura de un CELL en y = cellY (sobre el eje del HIVE, x = CELL_X). */
    private ArcPose aimedAtCell(double xIn, double yIn, double cellY)
    {
        double aim = Math.toDegrees(Math.atan2(cellY - yIn, CELL_X - xIn));
        return field(xIn, yIn, aim - SHOOTER_FACING_DEG);
    }

    /** y (lado rojo) de la pose del segundo lanzamiento, en la baldosa C5. */
    private double launch2Y()
    {
        return CELL2_OPENING_Y + LAUNCH_DISTANCE_IN;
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
