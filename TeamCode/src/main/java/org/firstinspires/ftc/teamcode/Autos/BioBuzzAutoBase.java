package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;

import java.util.function.BooleanSupplier;

/**
 * Base de todos los autónomos BIOBUZZ 2026-2027, SIN odometría ni coordenadas.
 *
 * Cada ruta es una lista de movimientos relativos al robot, por TIEMPO:
 *   adelante(in), atras(in), izquierda(in), derecha(in), girarIzquierda(grados), girarDerecha(grados).
 * Las pulgadas y los grados se convierten a segundos con 3 números de calibración
 * (ADELANTE_IN_POR_S, LADO_IN_POR_S, GIRO_GRADOS_POR_S). Mídelos con "Prueba - Calibrar tiempos".
 * Si un tramo se queda corto o se pasa, ajusta las pulgadas de ese paso en la rutina.
 *
 * Rojo y azul usan EXACTAMENTE los mismos movimientos: el lado azul es el rojo girado 180°, así que
 * visto desde el robot todo es igual (C1 -> D6, B6 -> E1, A4 -> F3, etc.).
 *
 *   LOADING_PARK : inclinado 45° junto al LOADING ZONE -> LEAVE -> PARK.                (3 + 5 = 8 pts)
 *   LOADING_TIP  : recto junto al LOADING ZONE -> LANZA 4 POLLEN al CELL -> PARK.        (20 + 3 + 5)
 *   GARDEN_TIP   : recto junto al GARDEN       -> LANZA 4 POLLEN al CELL -> PARK.        (20 + 3 + 5)
 *   C1_TIP       : C1 -> LANZA en C2 (TIP 1) -> recoge los 4 POLLEN del GARDEN
 *                  -> LANZA en C5 al otro CELL (TIP 2) -> PARK.                          (20 + 20 + 3 + 5)
 *   B6_TIP       : B6 -> baja por la columna B -> LANZA en C2 -> PARK.                   (20 + 3 + 5)
 *
 * HIVE TIP (20 pts en AUTO): solo se logra LANZANDO al CELL que mira hacia arriba (manual 10.5.1, G417).
 * Las distancias salen del FTC Competition Manual BIOBUZZ TU13 (secciones 9.4, 9.6, 10.3) y de un
 * robot de 18 x 18 in.
 */
public abstract class BioBuzzAutoBase extends LinearOpMode
{
    public enum Routine { LOADING_PARK, LOADING_TIP, GARDEN_TIP, C1_TIP, B6_TIP }

    protected abstract boolean isRed();

    protected abstract Routine routine();

    // ===== Calibración de movimiento (MÍDELA en tu robot, con batería cargada) =====
    // Potencia normal para avanzar, deslizar y girar.
    public static double DRIVE_POWER = 0.5;
    // Pulgadas que avanza el robot por segundo a DRIVE_POWER, hacia adelante/atrás.
    public static double ADELANTE_IN_POR_S = 30.0;
    // Pulgadas que se desliza por segundo a DRIVE_POWER (mecanum desliza más lento que avanza).
    public static double LADO_IN_POR_S = 24.0;
    // Grados que gira por segundo a DRIVE_POWER.
    public static double GIRO_GRADOS_POR_S = 180.0;
    // Pausa después de cada movimiento para que el robot se detenga del todo (motores en BRAKE).
    public static double PAUSA_ENTRE_PASOS_S = 0.15;

    // Segundos de espera al inicio (por si el compañero de alianza necesita pasar primero)
    public static double START_DELAY_S = 0.0;

    // ===== Lanzador (mismos motores que en Codigo) =====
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

    // ---- Recolección del GARDEN (solo C1_TIP, para el segundo TIP) ----
    public static double INTAKE_COLLECT_POWER = 0.5;   // igual que el intake de Codigo
    public static double COLLECT_POWER        = 0.3;   // más despacio para no empujar el POLLEN
    public static double COLLECT_SETTLE_S     = 0.4;   // intake encendido un poco más al terminar

    private static final double NOMINAL_VOLTAGE = 12.0;

    private ArcChasis chasis;
    private DcMotorEx shooter, intake;
    private VoltageSensor voltage;
    private ElapsedTime auto;
    private ElapsedTime spin;   // tiempo desde que se encendió el lanzador
    private String paso = "";

    @Override
    public void runOpMode()
    {
        // ----- Hardware: solo motores, sin Pinpoint -----
        DcMotorEx FL = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx FR = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx BL = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx BR = hardwareMap.get(DcMotorEx.class, "BR");
        voltage = hardwareMap.voltageSensor.iterator().next();
        chasis = new ArcChasis(FL, FR, BL, BR, voltage);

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

        while (opModeInInit())
        {
            telemetry.addData("Alianza", isRed() ? "ROJA" : "AZUL");
            telemetry.addData("Rutina", routine());
            showStartInstructions();
            telemetry.addData("Batería", "%.1f V", voltage.getVoltage());
            telemetry.update();
        }

        if (isStopRequested()) return;

        auto = new ElapsedTime();
        esperar(START_DELAY_S, "ESPERA INICIAL");

        switch (routine())
        {
            case LOADING_TIP:  loadingTip(); break;
            case GARDEN_TIP:   gardenTip();  break;
            case C1_TIP:       c1Tip();      break;
            case B6_TIP:       b6Tip();      break;
            default:           loadingPark(); break;
        }

        chasis.stop();
        if (shooter != null) shooter.setPower(0);
        if (intake != null) intake.setPower(0);
        while (opModeIsActive())
        {
            telemetry.addData("Estado", "TERMINADO en %.1f s", auto.seconds());
            telemetry.update();
        }
    }

    // ======================================================================================
    //  RUTINAS. Las distancias están medidas en el lado ROJO; el azul hace exactamente lo mismo.
    // ======================================================================================

    /** A4 inclinado 45°, esquina contra la pared de la alianza -> LEAVE -> PARK en el LOADING ZONE (A5). */
    private void loadingPark()
    {
        adelante(12);          // LEAVE: se separa de la pared
        girarIzquierda(45);    // queda recto, mirando a la pared trasera
        adelante(18);          // sube hasta el LOADING ZONE
        izquierda(11);         // se pega a la pared de la alianza, dentro del LOADING ZONE
    }

    /** A4 recto, costado contra la pared de la alianza -> lanza desde C2 -> PARK en A5. */
    private void loadingTip()
    {
        shooterOn();           // el lanzador acelera mientras el robot camina
        derecha(23);           // se separa de la pared (lejos del FLOWER) hasta el carril B
        atras(55.5);           // baja por la columna B hasta la fila 2
        derecha(27);           // C2, enfrente de la abertura del CELL
        lanzar();
        parkDesdeC2();
    }

    /** Columna A sobre la costura 1/2 (arriba del GARDEN), recto -> lanza desde C2 -> PARK en A5. */
    private void gardenTip()
    {
        shooterOn();
        derecha(50);           // se desliza por la fila 2 hasta C2
        adelante(5.5);         // a 24 in de la abertura del CELL
        lanzar();
        parkDesdeC2();
    }

    /** B6, frente contra la pared trasera -> baja por la columna B -> lanza desde C2 -> PARK en A5. */
    private void b6Tip()
    {
        shooterOn();
        derecha(2);
        atras(105.5);          // baja en reversa por la columna B hasta la fila 2
        derecha(27);           // C2
        lanzar();
        parkDesdeC2();
    }

    /**
     * C1, parte trasera contra la pared del público, centrado frente al HIVE y mirando hacia él.
     * TIP 1 desde C2 -> recoge los 4 POLLEN del GARDEN -> TIP 2 desde C5 -> PARK en A5.
     */
    private void c1Tip()
    {
        // ---- TIP 1 ----
        shooterOn();
        adelante(20.5);        // C2: 24 in delante de la abertura del CELL
        lanzar();

        // ---- Recoger el POLLEN del GARDEN (A1) ----
        girarIzquierda(180);   // ahora mira a la pared del público
        derecha(33);           // hacia la columna A
        adelante(15.5);        // se acerca al GARDEN

        intake.setPower(INTAKE_COLLECT_POWER);
        adelante(4.5, COLLECT_POWER);    // el frente queda sobre el GARDEN
        derecha(16.5, COLLECT_POWER);    // barre el GARDEN hacia la esquina
        esperar(COLLECT_SETTLE_S, "RECOGIENDO POLLEN");
        intake.setPower(0);

        // ---- TIP 2 (el otro CELL ya quedó hacia arriba) ----
        shooterOn();           // acelera mientras va a C5
        izquierda(22.5);       // sale de la esquina al carril B
        atras(105);            // sube en reversa por la columna B hasta la fila 5
        izquierda(27);         // C5, enfrente de la abertura del otro CELL
        lanzar();

        // ---- PARK en A5 sin girar ----
        derecha(49);
        adelante(6.5);
    }

    /** Desde C2 mirando a la pared trasera: rodea el HIVE por la columna B y se estaciona en A5. */
    private void parkDesdeC2()
    {
        izquierda(27);         // regresa al carril B
        adelante(78.5);        // sube por la columna B hasta la fila 5
        izquierda(22);         // entra al LOADING ZONE, junto a la pared de la alianza
    }

    // ======================================================================================
    //  MOVIMIENTOS POR TIEMPO (relativos al robot)
    // ======================================================================================

    protected void adelante(double in)            { mover(1, 0, in, DRIVE_POWER, "ADELANTE"); }
    protected void adelante(double in, double p)  { mover(1, 0, in, p, "ADELANTE"); }
    protected void atras(double in)               { mover(-1, 0, in, DRIVE_POWER, "ATRÁS"); }
    protected void izquierda(double in)           { mover(0, 1, in, DRIVE_POWER, "IZQUIERDA"); }
    protected void derecha(double in)             { mover(0, -1, in, DRIVE_POWER, "DERECHA"); }
    protected void derecha(double in, double p)   { mover(0, -1, in, p, "DERECHA"); }

    /** Gira en sentido antihorario los grados dados. */
    protected void girarIzquierda(double grados)  { girar(1, grados); }

    /** Gira en sentido horario los grados dados. */
    protected void girarDerecha(double grados)    { girar(-1, grados); }

    /**
     * Avanza (fwd = ±1) o se desliza (left = ±1) 'in' pulgadas, calculando el tiempo con la calibración.
     * La velocidad se supone proporcional a la potencia.
     */
    private void mover(double fwd, double left, double in, double power, String nombre)
    {
        double inPorS = (left != 0 ? LADO_IN_POR_S : ADELANTE_IN_POR_S) * power / DRIVE_POWER;
        double segundos = Math.abs(in) / inPorS;
        manejar(fwd * power, left * power, 0, segundos, String.format("%s %.1f in", nombre, in));
    }

    private void girar(double sentido, double grados)
    {
        double segundos = Math.abs(grados) / GIRO_GRADOS_POR_S;
        manejar(0, 0, sentido * DRIVE_POWER, segundos,
                String.format("GIRO %s %.0f°", sentido > 0 ? "IZQ" : "DER", grados));
    }

    /** Aplica la potencia durante 'segundos' (compensada por voltaje en ArcChasis) y luego frena. */
    private void manejar(double forward, double left, double turn, double segundos, String nombre)
    {
        paso = nombre;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < segundos)
        {
            chasis.autoDrive(forward, left, turn);
            mostrar(String.format("%.2f / %.2f s", t.seconds(), segundos));
        }
        chasis.stop();
        esperar(PAUSA_ENTRE_PASOS_S, nombre);
    }

    /** Robot quieto durante 'segundos'. */
    private void esperar(double segundos, String nombre)
    {
        esperarHasta(segundos, nombre, () -> false);
    }

    /** Robot quieto hasta que 'listo' sea verdadero o pasen 'maxSegundos'. */
    private void esperarHasta(double maxSegundos, String nombre, BooleanSupplier listo)
    {
        paso = nombre;
        chasis.stop();
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < maxSegundos && !listo.getAsBoolean())
        {
            mostrar("");
        }
    }

    private void mostrar(String detalle)
    {
        telemetry.addData("Paso", paso);
        if (!detalle.isEmpty()) telemetry.addData("Tiempo del paso", detalle);
        telemetry.addData("Tiempo AUTO", "%.1f s", auto.seconds());
        if (shooter != null) telemetry.addData("Lanzador", "%.0f / %.0f rpm", shooterRpm(), SHOOTER_RPM);
        telemetry.update();
    }

    // ======================================================================================
    //  LANZADOR
    // ======================================================================================

    /** Lanza los POLLEN cargados uno por uno, con el robot detenido. */
    private void lanzar()
    {
        // 1) Esperar a que el lanzador llegue a su velocidad (ya venía acelerando durante el camino)
        if (SHOOTER_USE_VELOCITY)
            esperarHasta(SHOOTER_READY_TIMEOUT_S, "ACELERANDO", this::shooterReady);
        else
            esperar(Math.max(0, SHOOTER_SPINUP_S - spin.seconds()), "ACELERANDO");

        for (int i = 0; i < PRELOAD_COUNT && opModeIsActive(); i++)
        {
            String nombre = "LANZANDO " + (i + 1) + "/" + PRELOAD_COUNT;

            // 2) Empujar UN POLLEN. Con encoder: se deja de empujar en cuanto la rueda baja de
            //    velocidad (el POLLEN ya pasó), así el siguiente no sale pegado y más débil.
            intake.setPower(FEED_POWER);
            esperarHasta(FEED_MAX_S, nombre,
                    () -> SHOOTER_USE_VELOCITY && shooterRpm() < SHOOTER_RPM - 2 * SHOOTER_RPM_TOLERANCE);
            intake.setPower(0);

            // 3) Pausa mínima y esperar a que la rueda recupere la velocidad antes del siguiente
            esperar(FEED_GAP_MIN_S, "RECUPERANDO");
            if (SHOOTER_USE_VELOCITY)
                esperarHasta(SHOOTER_READY_TIMEOUT_S, "RECUPERANDO", this::shooterReady);
            else
                esperar(SHOOTER_RECOVER_S, "RECUPERANDO");
        }

        shooter.setPower(0);
        intake.setPower(0);
    }

    /** Enciende el lanzador: por velocidad (encoder) o por potencia compensada por voltaje. */
    private void shooterOn()
    {
        spin = new ElapsedTime();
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

    private double voltageComp(double power)
    {
        double v = voltage.getVoltage();
        if (v < 1.0) return power;
        return Math.min(1.0, power * (NOMINAL_VOLTAGE / v));
    }

    // ======================================================================================
    //  INSTRUCCIONES DE COLOCACIÓN (la ruta depende de empezar EXACTAMENTE aquí)
    // ======================================================================================

    private void showStartInstructions()
    {
        boolean red = isRed();
        switch (routine())
        {
            case C1_TIP:
                telemetry.addLine("Robot RECTO en la baldosa " + (red ? "C1" : "D6") + ", parte trasera contra la pared "
                        + (red ? "del público" : "trasera") + ",");
                telemetry.addLine("centrado frente al HIVE " + (red ? "rojo" : "azul") + " y mirando hacia él"
                        + " (" + (red ? "12.75 in a la izquierda de la línea central" : "12.75 in a la derecha de la línea central") + ").");
                telemetry.addLine("2 TIPS: lanza en " + (red ? "C2" : "D5") + ", recoge el POLLEN del GARDEN y lanza en "
                        + (red ? "C5" : "D2") + ". Deja libre el GARDEN para este robot.");
                break;
            case B6_TIP:
                telemetry.addLine("Robot RECTO en la baldosa " + (red ? "B6" : "E1") + ", el FRENTE contra la pared "
                        + (red ? "trasera" : "del público") + ",");
                telemetry.addLine("6 in hacia la pared de la alianza desde el centro de la baldosa, sin tocar el FLOWER.");
                break;
            case GARDEN_TIP:
                telemetry.addLine("Robot RECTO mirando a la pared " + (red ? "trasera" : "del público")
                        + ", costado contra la pared de la alianza,");
                telemetry.addLine("centrado sobre la costura " + (red ? "1/2" : "5/6")
                        + ", sin tocar el POLLEN del GARDEN ni el FLOWER.");
                break;
            case LOADING_TIP:
                telemetry.addLine("Robot RECTO mirando a la pared " + (red ? "trasera" : "del público")
                        + ", costado contra la pared de la alianza,");
                telemetry.addLine("baldosa " + (red ? "A4" : "F3") + ", 2 in fuera de la cinta del LOADING ZONE ("
                        + (red ? "A5" : "F2") + ").");
                break;
            default:
                telemetry.addLine("Robot inclinado 45° (frente hacia el HIVE y la pared "
                        + (red ? "trasera" : "del público") + "), una esquina tocando la pared de la alianza,");
                telemetry.addLine("baldosa " + (red ? "A4" : "F3") + ", 2 in fuera de la cinta del LOADING ZONE ("
                        + (red ? "A5" : "F2") + ").");
                break;
        }
        if (routine() != Routine.LOADING_PARK) telemetry.addLine("Con 4 POLLEN cargados para lanzar al CELL.");
    }
}
