package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * Subsistema do braço de 2 servos responsável por liberar os pollens da flor
 * no desafio da temporada BIOBUZZ.
 *
 * Nomes esperados no HardwareMap: "servoBraco1" e "servoBraco2".
 */
@Config
public class PollenArmSubsystem {

    /** Estados pré-definidos de operação do braço. */
    public enum ArmState {
        STOW,           // Recolhido dentro do perímetro do robô
        READY,          // Posição intermediária de aproximação da flor
        RELEASE_POLLEN  // Posição estendida para liberar os pollens
    }

    // Posições calibráveis ao vivo no FTC Dashboard (0.0 a 1.0)
    public static double ARM_STOW_POS = 0.10;
    public static double ARM_READY_POS = 0.50;
    public static double ARM_RELEASE_POS = 0.85;

    // Se true, o servo 2 recebe (1.0 - pos) para trabalhar espelhado em relação ao servo 1
    public static boolean ARM_SERVO2_MIRRORED = true;
    // Pequeno ajuste fino caso os dois servos tenham diferença mecânica de zero
    public static double ARM_SERVO2_OFFSET = 0.0;

    private final Servo servoBraco1;
    private final Servo servoBraco2;

    private ArmState currentState = ArmState.STOW;
    private double currentPosition = ARM_STOW_POS;

    public PollenArmSubsystem(HardwareMap hardwareMap) {
        servoBraco1 = hardwareMap.get(Servo.class, "servoBraco1");
        servoBraco2 = hardwareMap.get(Servo.class, "servoBraco2");
        stow(); // Inicia recolhido por segurança
    }

    /** Recolhe o braço para dentro do robô. */
    public void stow() {
        currentState = ArmState.STOW;
        setPosition(ARM_STOW_POS);
    }

    /** Move o braço para a posição de aproximação da flor. */
    public void ready() {
        currentState = ArmState.READY;
        setPosition(ARM_READY_POS);
    }

    /** Aciona o braço na posição de liberar os pollens da flor. */
    public void releasePollen() {
        currentState = ArmState.RELEASE_POLLEN;
        setPosition(ARM_RELEASE_POS);
    }

    /**
     * Avança ciclicamente entre os estados: STOW -> READY -> RELEASE_POLLEN -> STOW.
     * Ideal para controle rápido com apenas um botão (R1 ou Y).
     */
    public void cycleState() {
        switch (currentState) {
            case STOW:
                ready();
                break;
            case READY:
                releasePollen();
                break;
            case RELEASE_POLLEN:
            default:
                stow();
                break;
        }
    }

    /**
     * Aplica a mesma posição sincronizada nos dois servos do braço (respeitando espelhamento e offset).
     */
    public void setPosition(double pos) {
        currentPosition = Math.max(0.0, Math.min(1.0, pos));
        double pos2 = ARM_SERVO2_MIRRORED ? (1.0 - currentPosition) : currentPosition;
        pos2 = Math.max(0.0, Math.min(1.0, pos2 + ARM_SERVO2_OFFSET));

        servoBraco1.setPosition(currentPosition);
        servoBraco2.setPosition(pos2);
    }

    public ArmState getState() {
        return currentState;
    }

    public double getPosition() {
        return currentPosition;
    }
}
