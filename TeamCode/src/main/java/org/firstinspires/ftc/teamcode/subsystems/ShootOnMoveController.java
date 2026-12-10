package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

/**
 * Controlador de Shoot-on-Move (tiro em movimento) para a temporada BIOBUZZ.
 *
 * Calcula o ângulo compensado da turret, o feedforward de velocidade angular (para
 * anular o giro do chassi) e o RPM alvo do shooter usando a pose (X, Y, Heading)
 * e as velocidades (Vx, Vy, Omega) fornecidas pelo subsistema de odometria Pinpoint.
 */
@Config
public class ShootOnMoveController {

    /** Aliança da partida para selecionar qual gol mirar. */
    public enum Alliance {
        BLUE,
        RED
    }

    // Linha divisória da arena em polegadas (72.0 = metade padrão de um campo FTC de 144")
    // Se SPLIT_BY_Y = false, divide pelo eixo X; se true, divide pelo eixo Y
    public static boolean SPLIT_BY_Y = false;
    public static double ARENA_MID_LINE_IN = 72.0;

    // Aliança AZUL: Alvo 1 (lado < 72") e Alvo 2 (lado >= 72")
    public static double TARGET_BLUE_1_X = 0.0;
    public static double TARGET_BLUE_1_Y = 36.0;
    public static double TARGET_BLUE_2_X = 0.0;
    public static double TARGET_BLUE_2_Y = 108.0;

    // Aliança VERMELHA: Alvo 1 (lado < 72") e Alvo 2 (lado >= 72")
    public static double TARGET_RED_1_X = 144.0;
    public static double TARGET_RED_1_Y = 36.0;
    public static double TARGET_RED_2_X = 144.0;
    public static double TARGET_RED_2_Y = 108.0;

    // Deslocamento físico do eixo da turret em relação ao centro do robô (polegadas, frame do robô)
    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    // Offset de calibração caso o zero mecânico da turret não coincida exatamente com a frente do robô
    public static double TURRET_ZERO_OFFSET_DEG = 0.0;

    // Multiplicador do avanço de mira (1.0 = compensação física pura; ajuste se o tiro atrasar/adiantar)
    public static double VELOCITY_LEAD_GAIN = 1.0;

    // Tabela de interpolação linear por partes: Distância (pol.) -> RPM e Tempo de Voo (s)
    // Basta calibrar estes 3 pontos (perto, médio, longe) no campo pelo FTC Dashboard
    public static double DIST_NEAR_IN = 24.0;
    public static double DIST_MID_IN = 60.0;
    public static double DIST_FAR_IN = 108.0;

    public static double RPM_NEAR = 2800.0;
    public static double RPM_MID = 3600.0;
    public static double RPM_FAR = 4600.0;

    public static double FLIGHT_TIME_NEAR_S = 0.28;
    public static double FLIGHT_TIME_MID_S = 0.52;
    public static double FLIGHT_TIME_FAR_S = 0.85;

    // Faixa de distância válida para indicar se o robô está em alcance útil de disparo
    public static double MIN_RANGE_IN = 15.0;
    public static double MAX_RANGE_IN = 135.0;

    private Alliance alliance = Alliance.BLUE;

    /**
     * Resultado completo do cálculo de Shoot-on-Move para o ciclo atual.
     */
    public static class ShootSolution {
        public final double targetTurretAngleDeg;      // Ângulo alvo da turret relativo ao robô (graus)
        public final double turretFeedforwardDegPerSec;// Feedforward angular (-omega do robô) em graus/s
        public final double targetRPM;                 // RPM compensado pela distância efetiva
        public final double rawDistanceInches;         // Distância estática real até o alvo
        public final double effectiveDistanceInches;   // Distância até o alvo virtual (compensando movimento)
        public final double flightTimeSec;             // Tempo de voo estimado do projétil
        public final boolean inRange;                  // true se está dentro da faixa [MIN_RANGE_IN, MAX_RANGE_IN]
        public final int activeTargetIndex;            // 1 ou 2 conforme a metade da arena

        public ShootSolution(
                double targetTurretAngleDeg,
                double turretFeedforwardDegPerSec,
                double targetRPM,
                double rawDistanceInches,
                double effectiveDistanceInches,
                double flightTimeSec,
                boolean inRange,
                int activeTargetIndex
        ) {
            this.targetTurretAngleDeg = targetTurretAngleDeg;
            this.turretFeedforwardDegPerSec = turretFeedforwardDegPerSec;
            this.targetRPM = targetRPM;
            this.rawDistanceInches = rawDistanceInches;
            this.effectiveDistanceInches = effectiveDistanceInches;
            this.flightTimeSec = flightTimeSec;
            this.inRange = inRange;
            this.activeTargetIndex = activeTargetIndex;
        }
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    /** Alterna entre aliança BLUE e RED. */
    public void toggleAlliance() {
        alliance = (alliance == Alliance.BLUE) ? Alliance.RED : Alliance.BLUE;
    }

    /** Atalho que lê diretamente pose e velocidades do OdometrySubsystem. */
    public ShootSolution calculate(OdometrySubsystem odometry) {
        return calculate(
                odometry.getX(),
                odometry.getY(),
                odometry.getHeadingRad(),
                odometry.getVx(),
                odometry.getVy(),
                odometry.getOmegaRad()
        );
    }

    /**
     * Resolve a mira dinâmica em movimento usando o método do Alvo Virtual Iterativo:
     * P_virtual = P_alvo - V_turret * t_voo.
     */
    public ShootSolution calculate(
            double robotX,
            double robotY,
            double headingRad,
            double robotVx,
            double robotVy,
            double omegaRad
    ) {
        // Seleciona o alvo 1 ou 2 com base na metade da arena em que o robô está
        double splitCoord = SPLIT_BY_Y ? robotY : robotX;
        boolean firstHalf = splitCoord < ARENA_MID_LINE_IN;
        int activeTargetIndex = firstHalf ? 1 : 2;

        double targetX;
        double targetY;
        if (alliance == Alliance.BLUE) {
            targetX = firstHalf ? TARGET_BLUE_1_X : TARGET_BLUE_2_X;
            targetY = firstHalf ? TARGET_BLUE_1_Y : TARGET_BLUE_2_Y;
        } else {
            targetX = firstHalf ? TARGET_RED_1_X : TARGET_RED_2_X;
            targetY = firstHalf ? TARGET_RED_1_Y : TARGET_RED_2_Y;
        }

        double cos = Math.cos(headingRad);
        double sin = Math.sin(headingRad);

        // 1. Posição real do pivô da turret no campo (rotaciona o offset local pelo heading do robô)
        double turretX = robotX + TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin;
        double turretY = robotY + TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos;

        // 2. Velocidade real da turret no campo: V_robo + (omega x r_turret)
        double turretVx = robotVx - omegaRad * (TURRET_OFFSET_X * sin + TURRET_OFFSET_Y * cos);
        double turretVy = robotVy + omegaRad * (TURRET_OFFSET_X * cos - TURRET_OFFSET_Y * sin);

        // 3. Estimativa inicial com a distância estática
        double rawDist = Math.hypot(targetX - turretX, targetY - turretY);
        double flightTime = interpolateFlightTime(rawDist);

        double virtualTargetX = targetX;
        double virtualTargetY = targetY;
        double effectiveDist = rawDist;

        // 4. 3 iterações de ponto fixo para convergir o alvo virtual e o tempo de voo
        for (int i = 0; i < 3; i++) {
            virtualTargetX = targetX - turretVx * flightTime * VELOCITY_LEAD_GAIN;
            virtualTargetY = targetY - turretVy * flightTime * VELOCITY_LEAD_GAIN;
            effectiveDist = Math.hypot(virtualTargetX - turretX, virtualTargetY - turretY);
            flightTime = interpolateFlightTime(effectiveDist);
        }

        // 5. Converte o ângulo global de mira para o referencial local do robô
        double fieldAimRad = Math.atan2(virtualTargetY - turretY, virtualTargetX - turretX);
        double turretAngleDeg = wrap180(Math.toDegrees(fieldAimRad - headingRad) + TURRET_ZERO_OFFSET_DEG);

        // Feedforward negativo da velocidade angular do chassi para manter a turret travada durante giros
        double turretFeedforwardDegPerSec = -Math.toDegrees(omegaRad);

        // 6. Calcula o RPM pela distância efetiva (já compensa aproximação e afastamento)
        double targetRPM = interpolateRPM(effectiveDist);
        boolean inRange = effectiveDist >= MIN_RANGE_IN && effectiveDist <= MAX_RANGE_IN;

        return new ShootSolution(
                turretAngleDeg,
                turretFeedforwardDegPerSec,
                targetRPM,
                rawDist,
                effectiveDist,
                flightTime,
                inRange,
                activeTargetIndex
        );
    }

    private double interpolateRPM(double distIn) {
        return piecewiseLinear(distIn, DIST_NEAR_IN, DIST_MID_IN, DIST_FAR_IN, RPM_NEAR, RPM_MID, RPM_FAR);
    }

    private double interpolateFlightTime(double distIn) {
        return piecewiseLinear(
                distIn,
                DIST_NEAR_IN, DIST_MID_IN, DIST_FAR_IN,
                FLIGHT_TIME_NEAR_S, FLIGHT_TIME_MID_S, FLIGHT_TIME_FAR_S
        );
    }

    /**
     * Interpolação linear por partes entre 3 pontos (perto, médio, longe),
     * saturando nos extremos caso a distância saia da faixa.
     */
    private static double piecewiseLinear(
            double x,
            double x0, double x1, double x2,
            double y0, double y1, double y2
    ) {
        if (x <= x0) return y0;
        if (x >= x2) return y2;
        if (x <= x1) {
            double t = (x - x0) / Math.max(1e-6, (x1 - x0));
            return y0 + t * (y1 - y0);
        } else {
            double t = (x - x1) / Math.max(1e-6, (x2 - x1));
            return y1 + t * (y2 - y1);
        }
    }

    /** Normaliza qualquer ângulo em graus para [-180°, +180°]. */
    private static double wrap180(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }
}
