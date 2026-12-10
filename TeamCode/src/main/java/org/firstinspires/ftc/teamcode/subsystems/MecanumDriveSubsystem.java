package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Subsistema de tração Mecanum com 4 motores goBILDA.
 * Utiliza exatamente os nomes de hardware e direções definidos em Teste.java:
 * "fd" (Frente Direita), "td" (Trás Direita), "te" (Trás Esquerda) e "fe" (Frente Esquerda).
 */
@Config
public class MecanumDriveSubsystem {

    // Parâmetros ajustáveis ao vivo pelo FTC Dashboard
    public static double DRIVE_SPEED = 1.0;        // Multiplicador global de potência (0.0 a 1.0)
    public static double DEADZONE = 0.08;          // Zona morta dos analógicos para evitar drift parado
    public static double STRAFE_MULTIPLIER = 1.1;  // Compensa a perda mecânica natural no movimento lateral (strafe)

    // Instâncias dos 4 motores da base Mecanum
    private final DcMotorEx fd; // Frente Direita
    private final DcMotorEx td; // Trás Direita
    private final DcMotorEx te; // Trás Esquerda
    private final DcMotorEx fe; // Frente Esquerda

    // Últimas potências aplicadas (expostas para telemetria)
    private double powerFE = 0;
    private double powerTE = 0;
    private double powerFD = 0;
    private double powerTD = 0;

    public MecanumDriveSubsystem(HardwareMap hardwareMap) {
        // Mapeia os motores usando os mesmos nomes configurados no Robot Controller (Teste.java)
        fd = hardwareMap.get(DcMotorEx.class, "fd");
        td = hardwareMap.get(DcMotorEx.class, "td");
        te = hardwareMap.get(DcMotorEx.class, "te");
        fe = hardwareMap.get(DcMotorEx.class, "fe");

        // Motores do lado esquerdo invertidos para que potência positiva mova o robô para frente
        fe.setDirection(DcMotor.Direction.REVERSE);
        te.setDirection(DcMotor.Direction.REVERSE);
        fd.setDirection(DcMotor.Direction.FORWARD);
        td.setDirection(DcMotor.Direction.FORWARD);

        // Sem PID interno de velocidade (controle direto por potência) e freio ativo ao soltar os sticks
        for (DcMotorEx motor : new DcMotorEx[]{fe, te, fd, td}) {
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    /**
     * Condução Robot-Centric (em relação à frente do robô).
     *
     * @param forward movimento frente/trás (+ para frente)
     * @param strafe  movimento lateral (+ para esquerda, mantendo a convenção de Teste.java)
     * @param turn    rotação no próprio eixo (+ horário)
     */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        // Aplica zona morta em cada eixo do controle
        double y = Math.abs(forward) > DEADZONE ? forward : 0.0;
        double x = Math.abs(strafe) > DEADZONE ? strafe * STRAFE_MULTIPLIER : 0.0;
        double rx = Math.abs(turn) > DEADZONE ? turn : 0.0;

        // Normaliza as potências para nunca ultrapassar 1.0 mesmo combinando frente + strafe + giro
        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        powerFE = ((y + x + rx) / denominator) * DRIVE_SPEED;
        powerTE = ((y - x + rx) / denominator) * DRIVE_SPEED;
        powerFD = ((y - x - rx) / denominator) * DRIVE_SPEED;
        powerTD = ((y + x - rx) / denominator) * DRIVE_SPEED;

        fe.setPower(powerFE);
        te.setPower(powerTE);
        fd.setPower(powerFD);
        td.setPower(powerTD);
    }

    /**
     * Condução Field-Centric (em relação ao campo, independente de para onde o robô aponta).
     * Rotaciona o vetor do joystick pelo negativo do heading atual do robô.
     *
     * @param fieldForward movimento desejado no eixo X do campo
     * @param fieldStrafe  movimento desejado no eixo Y do campo
     * @param turn         rotação do robô
     * @param headingRad   orientação atual do robô em radianos (vinda da Pinpoint)
     */
    public void driveFieldCentric(double fieldForward, double fieldStrafe, double turn, double headingRad) {
        double cos = Math.cos(-headingRad);
        double sin = Math.sin(-headingRad);

        // Matriz de rotação 2D: converte comandos do referencial do campo para o referencial do robô
        double robotForward = fieldForward * cos - fieldStrafe * sin;
        double robotStrafe = fieldForward * sin + fieldStrafe * cos;

        driveRobotCentric(robotForward, robotStrafe, turn);
    }

    /**
     * Para imediatamente todos os motores da tração.
     */
    public void stop() {
        powerFE = 0;
        powerTE = 0;
        powerFD = 0;
        powerTD = 0;
        fe.setPower(0);
        te.setPower(0);
        fd.setPower(0);
        td.setPower(0);
    }

    public double getPowerFE() { return powerFE; }
    public double getPowerTE() { return powerTE; }
    public double getPowerFD() { return powerFD; }
    public double getPowerTD() { return powerTD; }
}
