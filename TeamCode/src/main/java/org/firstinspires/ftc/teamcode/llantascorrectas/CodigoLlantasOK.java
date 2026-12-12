package org.firstinspires.ftc.teamcode.llantascorrectas;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.diagnostico.DiagnosticoChasis;

/**
 * TeleOp para las llantas en posición correcta. Intake y shooter IGUALES a "Codigo" (mismos
 * botones y potencias). Cambia solo el chasis:
 * <ul>
 *     <li>stick izquierdo arriba = adelante, a la izquierda = de lado a la izquierda;
 *     stick derecho a la derecha = gira a favor del reloj;</li>
 *     <li>la batería se lee 4 veces por segundo (antes 3 veces por ciclo);</li>
 *     <li>registra el chasis 10 veces por segundo en /sdcard/FIRST/arcadia_logs/.</li>
 * </ul>
 */
@Disabled // Oculto 12-dic: en la DS solo "TeleOp" y "Auto Izquierda 10 cm"
@TeleOp(name = "Codigo (llantas OK)", group = "Competencia")
public class CodigoLlantasOK extends OpMode {

    /** Potencia máxima del chasis (0.5 = como "Codigo"). */
    public static double VELOCIDAD_MAX = 0.5;

    /** Registrar el chasis en el log (10 veces por segundo). */
    public static boolean LOG = true;

    private static final double NOMINAL_VOLTAGE = 12.0;

    private ChasisCorrecto chasis;
    private DcMotorEx intake;
    private DcMotorEx shooter;
    private VoltageSensor voltagesensor;
    private DiagnosticoChasis diag;
    private final ElapsedTime relojLog = new ElapsedTime();

    @Override
    public void init() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "FL");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "FR");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "BL");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "BR");
        voltagesensor = hardwareMap.voltageSensor.iterator().next();
        chasis = new ChasisCorrecto(fl, fr, bl, br, voltagesensor);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        if (LOG) {
            diag = new DiagnosticoChasis(hardwareMap, "teleop_llantasok", fl, fr, bl, br);
        }
    }

    @Override
    public void loop() {
        chasis.mover(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x,
                VELOCIDAD_MAX);

        // ---- Intake y shooter: igual que "Codigo" ----
        if (gamepad1.right_bumper) {
            intake.setPower(0.5);
        } else if (gamepad1.left_bumper) {
            intake.setPower(-0.5);
        } else {
            intake.setPower(0);
        }

        if (gamepad1.right_trigger != 0) {
            shooter.setPower(getVoltageCompesatePower(0.95));
        } else if (gamepad1.left_trigger != 0) {
            shooter.setPower(0);
        }

        if (diag != null && relojLog.seconds() >= 0.1) {
            relojLog.reset();
            diag.actualizar();
            diag.registrar("TELEOP", chasis.ultimo(), 0);
        }
        telemetry.addData("Chasis FL/FR/BL/BR", "%.2f / %.2f / %.2f / %.2f",
                chasis.ultimo()[0], chasis.ultimo()[1], chasis.ultimo()[2], chasis.ultimo()[3]);
    }

    @Override
    public void stop() {
        if (diag != null) {
            diag.cerrar();
        }
    }

    private double getVoltageCompesatePower(double targetPower) {
        double currentVoltage = voltagesensor.getVoltage();
        if (currentVoltage < 1.0) return targetPower;
        return targetPower * (NOMINAL_VOLTAGE / currentVoltage);
    }
}
