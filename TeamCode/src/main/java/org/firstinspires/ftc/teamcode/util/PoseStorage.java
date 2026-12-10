package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.teamcode.subsystems.ShootOnMoveController;

/**
 * Armazena em memória a última pose conhecida do robô e a aliança selecionada
 * durante a transição entre o modo Autônomo e o TeleOp.
 *
 * Como os campos são estáticos, eles permanecem salvos enquanto o aplicativo
 * do Robot Controller estiver aberto entre um OpMode e outro.
 */
public class PoseStorage {

    // Coordenadas globais em polegadas e orientação em radianos
    public static double x = 0.0;
    public static double y = 0.0;
    public static double headingRad = 0.0;

    // Indica se já existe uma pose válida salva (evita sobrescrever com zeros)
    public static boolean hasStoredPose = false;

    // Aliança ativa usada pelo ShootOnMoveController para escolher o alvo (Azul ou Vermelho)
    public static ShootOnMoveController.Alliance alliance = ShootOnMoveController.Alliance.BLUE;

    /**
     * Salva a pose atual do robô ao final do Autônomo ou TeleOp.
     */
    public static void save(double xIn, double yIn, double headingRadians) {
        x = xIn;
        y = yIn;
        headingRad = headingRadians;
        hasStoredPose = true;
    }

    /**
     * Limpa a pose salva (útil ao resetar manualmente a odometria para (0, 0, 0)).
     */
    public static void clear() {
        x = 0.0;
        y = 0.0;
        headingRad = 0.0;
        hasStoredPose = false;
    }
}
