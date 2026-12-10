package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * Subsistema de Odometria usando o computador de odometria goBILDA Pinpoint
 * conectado a 2 pods goBILDA 4-Bar.
 *
 * Fornece a pose global (X, Y em polegadas, Heading em radianos) e as velocidades
 * instantâneas (Vx, Vy, Omega) necessárias para o controle Field-Centric e o Shoot-on-Move.
 */
@Config
public class OdometrySubsystem {

    public static String PINPOINT_NAME = "pinpoint";

    // Pose inicial padrão caso o TeleOp seja iniciado sem ter rodado o Autônomo antes
    public static double START_X_IN = 8.0;
    public static double START_Y_IN = 8.0;
    public static double START_HEADING_DEG = 0.0;

    // Offsets físicos dos pods em relação ao centro do robô (valores de pedro/Constants.java)
    public static double X_POD_OFFSET_IN = 4.724851593257874;
    public static double Y_POD_OFFSET_IN = -121.22012641486222;
    public static boolean X_POD_REVERSED = false;
    public static boolean Y_POD_REVERSED = false;

    private final GoBildaPinpointDriver pinpoint;

    // Pose inicial herdada do PoseStorage (caso o TeleOp comece logo após o Autônomo)
    private double startX = 0.0;
    private double startY = 0.0;
    private double startHeadingRad = 0.0;

    // Pose e velocidades atuais já convertidas para o referencial do campo
    private double x = 0.0;
    private double y = 0.0;
    private double headingRad = 0.0;

    private double vx = 0.0;
    private double vy = 0.0;
    private double omegaRad = 0.0;

    // Offset opcional quando o piloto pressiona Start para zerar a frente do Field-Centric
    private double headingZeroOffsetRad = 0.0;

    public OdometrySubsystem(HardwareMap hardwareMap) {
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, PINPOINT_NAME);

        // Configura offsets, resolução dos pods 4-Bar e direção dos encoders na Pinpoint
        pinpoint.setOffsets(X_POD_OFFSET_IN, Y_POD_OFFSET_IN, DistanceUnit.INCH);
        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        pinpoint.setEncoderDirections(
                X_POD_REVERSED
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                Y_POD_REVERSED
                        ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                        : GoBildaPinpointDriver.EncoderDirection.FORWARD
        );

        // Zera os contadores internos e recalibra a IMU da Pinpoint
        pinpoint.resetPosAndIMU();

        // Se houver pose salva do Autônomo, usa ela; caso contrário, usa a pose inicial configurada no Dashboard
        if (PoseStorage.hasStoredPose) {
            startX = PoseStorage.x;
            startY = PoseStorage.y;
            startHeadingRad = PoseStorage.headingRad;
        } else {
            startX = START_X_IN;
            startY = START_Y_IN;
            startHeadingRad = Math.toRadians(START_HEADING_DEG);
        }
        x = startX;
        y = startY;
        headingRad = startHeadingRad;
    }

    /**
     * Deve ser chamado uma vez por ciclo do loop() para atualizar pose e velocidades.
     */
    public void update() {
        pinpoint.update();

        // Leituras locais da Pinpoint desde o reset no init()
        double px = pinpoint.getPosX(DistanceUnit.INCH);
        double py = pinpoint.getPosY(DistanceUnit.INCH);
        double ph = pinpoint.getHeading(AngleUnit.RADIANS);

        // Rotaciona o deslocamento local pelo ângulo inicial salvo e soma à posição inicial
        double cos = Math.cos(startHeadingRad);
        double sin = Math.sin(startHeadingRad);

        x = startX + (px * cos - py * sin);
        y = startY + (px * sin + py * cos);
        headingRad = wrapRadians(startHeadingRad + ph - headingZeroOffsetRad);

        // Rotaciona também o vetor de velocidade para o referencial global do campo
        double pvx = pinpoint.getVelX(DistanceUnit.INCH);
        double pvy = pinpoint.getVelY(DistanceUnit.INCH);
        vx = pvx * cos - pvy * sin;
        vy = pvx * sin + pvy * cos;
        omegaRad = pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS);
    }

    /**
     * Define o heading atual como 0° para o modo Field-Centric do piloto,
     * mantendo as coordenadas X e Y intactas no campo.
     */
    public void zeroFieldCentricHeading() {
        headingZeroOffsetRad = wrapRadians(startHeadingRad + pinpoint.getHeading(AngleUnit.RADIANS));
    }

    /**
     * Zera completamente a odometria e limpa qualquer pose salva no PoseStorage.
     */
    public void resetPose() {
        pinpoint.resetPosAndIMU();
        startX = 0.0;
        startY = 0.0;
        startHeadingRad = 0.0;
        headingZeroOffsetRad = 0.0;
        PoseStorage.clear();
    }

    public double getX() { return x; }
    public double getY() { return y; }
    public double getHeadingRad() { return headingRad; }
    public double getHeadingDeg() { return Math.toDegrees(headingRad); }
    public double getVx() { return vx; }
    public double getVy() { return vy; }
    public double getOmegaRad() { return omegaRad; }

    /**
     * Mantém qualquer ângulo dentro do intervalo [-PI, +PI].
     */
    public static double wrapRadians(double angle) {
        while (angle > Math.PI) angle -= 2.0 * Math.PI;
        while (angle < -Math.PI) angle += 2.0 * Math.PI;
        return angle;
    }
}
