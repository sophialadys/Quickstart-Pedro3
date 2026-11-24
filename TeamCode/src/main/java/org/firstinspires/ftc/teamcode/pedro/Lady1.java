package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Lady1")
public class Lady1 extends OpMode {

    DcMotor fe, fd, td, te;

    double AzulFE;
    double AzulTD;
    double VermelhoTE;
    double VermelhoFD;

    boolean SpinMode = true;       // true = giro normal, false = giro rápido (1.8x)
    boolean lastStickButton = false;

    @Override
    public void init() {

        fd = hardwareMap.get(DcMotor.class, "FD");
        fe = hardwareMap.get(DcMotor.class, "FE");
        te = hardwareMap.get(DcMotor.class, "TE");
        td = hardwareMap.get(DcMotor.class, "TD");

        fe.setDirection(DcMotorSimple.Direction.REVERSE);
        te.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {

        /*-----Movimentação-----*/

        double xEsquerdo = gamepad1.left_stick_x;
        double yEsquerdo = -gamepad1.left_stick_y;
        double giro = gamepad1.right_stick_x;

        // alterna o modo de giro apenas uma vez por clique
        if (gamepad1.right_stick_button && !lastStickButton) {
            SpinMode = !SpinMode;
        }
        lastStickButton = gamepad1.right_stick_button;

        double multiplicador = SpinMode ? 1.0 : 1.8;

        double FAzul = yEsquerdo + xEsquerdo;
        double FVermelho = yEsquerdo - xEsquerdo;

        AzulFE = FAzul + (giro * multiplicador);
        AzulTD = FAzul - (giro * multiplicador);
        VermelhoTE = FVermelho + (giro * multiplicador);
        VermelhoFD = FVermelho - (giro * multiplicador);

        fd.setPower(VermelhoFD);
        te.setPower(VermelhoTE);
        fe.setPower(AzulFE);
        td.setPower(AzulTD);

        telemetry.addData("SpinMode", SpinMode ? "Normal" : "Rápido");
        telemetry.update();
    }
}