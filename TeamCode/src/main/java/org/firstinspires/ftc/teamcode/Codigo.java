package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.ArcPlanner.Hardware.ArcChasis;

@TeleOp(name = "TeleOp")
public class Codigo extends OpMode {
    private DcMotorEx FL, FR, BL, BR;

    private VoltageSensor voltagesensor;

    private ArcChasis chasis;

    private DcMotorEx intake;

    private DcMotorEx shooter;

    private static double  NOMINAL_VOLTAGE = 12.0;

    @Override
    public void init(){
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        FL = hardwareMap.get(DcMotorEx.class, "FL");
        FR = hardwareMap.get(DcMotorEx.class, "FR");
        BL = hardwareMap.get(DcMotorEx.class, "BL");
        BR = hardwareMap.get(DcMotorEx.class, "BR");

        voltagesensor = hardwareMap.voltageSensor.iterator().next();

        chasis = new ArcChasis(FL, FR, BL, BR, voltagesensor);

        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop()
    {
        double joystickYL = gamepad1.left_stick_y;
        // Negativo: probado 12-dic, el movimiento de lado salía al revés (las llantas mecanum
        // están cambiadas de adelante para atrás).
        double joystickXL = -gamepad1.left_stick_x;
        // Negativo: con las direcciones de ArcChasis (12-dic, probadas en la cancha) así el
        // stick derecho a la derecha gira a la derecha.
        double joystickXR = -gamepad1.right_stick_x;

        chasis.RobotCentric(joystickXL, joystickYL, joystickXR);

        if (gamepad1.right_bumper)
        {
            intake.setPower(0.5);
        }
        else if (gamepad1.left_bumper)
        {
            intake.setPower(-0.5);
        }
        else
        {
            intake.setPower(0);
        }

        if (gamepad1.right_trigger != 0)
        {
            shooter.setPower(getVoltageCompesatePower(0.95));
        }
        else if (gamepad1.left_trigger!= 0)
        {
            shooter.setPower(0);
        }
    }

    private double getVoltageCompesatePower(double targetPower)
    {
        double currentVoltage = voltagesensor.getVoltage();

        if (currentVoltage < 1.0) return targetPower;

        return targetPower * (NOMINAL_VOLTAGE / currentVoltage);
    }
}