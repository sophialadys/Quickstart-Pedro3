package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Subsistema do Intake (1 motor goBILDA).
 * Usa exatamente a instância "intake" e direção REVERSE definidas em Teste.java.
 */
@Config
public class IntakeSubsystem {

    // Potências padrão configuráveis no FTC Dashboard
    public static double INTAKE_POWER = 1.0;   // Puxar / alimentar o shooter
    public static double OUTTAKE_POWER = -1.0; // Expelir elementos presos

    private final DcMotorEx intake;
    private double currentPower = 0.0;

    public IntakeSubsystem(HardwareMap hardwareMap) {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        intake.setDirection(DcMotor.Direction.REVERSE);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    /** Aciona o intake para coletar / alimentar o shooter. */
    public void in() {
        setPower(INTAKE_POWER);
    }

    /** Aciona o intake no sentido reverso para expelir. */
    public void out() {
        setPower(OUTTAKE_POWER);
    }

    /** Define uma potência específica [-1.0, 1.0] para o motor do intake. */
    public void setPower(double power) {
        currentPower = Math.max(-1.0, Math.min(1.0, power));
        intake.setPower(currentPower);
    }

    /** Para o motor do intake. */
    public void stop() {
        setPower(0.0);
    }

    public double getPower() {
        return currentPower;
    }

    public boolean isRunning() {
        return Math.abs(currentPower) > 0.01;
    }
}
