package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * Subsistema da Turret com 2 servos Taura BL35 em modo contínuo (CRServo)
 * e feedback analógico conectado nas portas analógicas 0 e 1.
 *
 * Instâncias no HardwareMap (alinhadas com Teste.java):
 * - "servoTurret1" e "servoTurret2" (CRServo)
 * - "turretEncoder" (porta analógica 0) e "turretEncoder1" (porta analógica 1, opcional)
 */
@Config
public class TurretSubsystem {

    // Nomes das entradas analógicas no HardwareMap
    public static String TURRET_ANALOG_0_NAME = "turretEncoder";
    public static String TURRET_ANALOG_1_NAME = "turretEncoder1";

    // Parâmetros de leitura dos sensores analógicos e relação de redução mecânica
    public static double TURRET_ANALOG_MAX_V = 3.3;     // Tensão máxima do sensor (3.3V no REV/Control Hub)
    public static double TURRET_GEAR_RATIO = 1.0;       // Relação entre o sensor e o giro real da turret
    public static double TURRET_INVERT_FEEDBACK = -1.0; // Inverte o sinal caso o sensor conte ao contrário (+1 ou -1)

    // Seleção de qual porta analógica usar: 0 = média das duas, 1 = apenas porta 0, 2 = apenas porta 1
    public static int ANALOG_FEEDBACK_MODE = 0;

    // Ganhos do controlador PD + Feedforward de atrito (kS) + Feedforward de velocidade angular (kFF)
    public static double TURRET_KP = 0.025;
    public static double TURRET_KD = 0.001;
    public static double TURRET_KS = 0.05;      // Impulso mínimo para vencer o atrito estático da engrenagem
    public static double TURRET_KFF_VEL = 0.002; // Compensa a rotação do chassi no Shoot-on-Move (power por deg/s)
    public static double TURRET_MAX_POWER = 1.0;
    public static double TURRET_DEADBAND_DEG = 1.0; // Margem em graus onde a turret não aplica força

    // Limites de software para evitar que a turret dê voltas demais e arrebente cabos
    public static double TURRET_MIN_DEG = -100.0;
    public static double TURRET_MAX_DEG = 100.0;
    public static double TURRET_STEP_DEG = 30.0; // Passo usado no ajuste manual (D-pad)

    private final CRServo servoTurret1;
    private final CRServo servoTurret2;
    private final AnalogInput turretSensor0;
    private final AnalogInput turretSensor1;

    private double currentAngleDeg = 0.0;
    private double targetAngleDeg = 0.0;
    private double targetAngularVelDegPerSec = 0.0;

    // Variáveis para rastreamento contínuo (unwrapping) quando o sensor passa de 360° para 0°
    private double lastRawDeg0 = 0.0;
    private double lastRawDeg1 = 0.0;
    private double lastError = 0.0;
    private double lastPower = 0.0;
    private boolean firstRead = true;

    public TurretSubsystem(HardwareMap hardwareMap) {
        servoTurret1 = hardwareMap.get(CRServo.class, "servoTurret1");
        servoTurret2 = hardwareMap.get(CRServo.class, "servoTurret2");
        servoTurret1.setDirection(DcMotorSimple.Direction.FORWARD);
        servoTurret2.setDirection(DcMotorSimple.Direction.FORWARD);

        // Porta analógica 0 é obrigatória; porta 1 é carregada automaticamente se existir no HardwareMap
        turretSensor0 = hardwareMap.get(AnalogInput.class, TURRET_ANALOG_0_NAME);
        turretSensor1 = hardwareMap.analogInput.contains(TURRET_ANALOG_1_NAME)
                ? hardwareMap.get(AnalogInput.class, TURRET_ANALOG_1_NAME)
                : null;

        // Inicializa a referência angular na posição em que o robô ligou (0°)
        lastRawDeg0 = readRawDegrees(turretSensor0);
        lastRawDeg1 = turretSensor1 != null ? readRawDegrees(turretSensor1) : lastRawDeg0;
        firstRead = false;
    }

    /**
     * Define o ângulo alvo da turret sem feedforward de velocidade angular.
     */
    public void setTargetAngle(double angleDeg) {
        setTargetAngle(angleDeg, 0.0);
    }

    /**
     * Define o ângulo alvo (respeitando os limites de software) e o feedforward de velocidade
     * angular (usado no Shoot-on-Move para contra-rotacionar enquanto o robô gira).
     */
    public void setTargetAngle(double angleDeg, double feedforwardDegPerSec) {
        double wrapped = wrap180(angleDeg);
        targetAngleDeg = Math.max(TURRET_MIN_DEG, Math.min(TURRET_MAX_DEG, wrapped));
        targetAngularVelDegPerSec = feedforwardDegPerSec;
    }

    /**
     * Soma um incremento ao ângulo alvo atual (usado no controle manual).
     */
    public void adjustTargetAngle(double deltaDeg) {
        setTargetAngle(targetAngleDeg + deltaDeg, 0.0);
    }

    /**
     * Redefine a posição atual da turret como 0°.
     */
    public void zeroAngle() {
        currentAngleDeg = 0.0;
        targetAngleDeg = 0.0;
        lastRawDeg0 = readRawDegrees(turretSensor0);
        if (turretSensor1 != null) {
            lastRawDeg1 = readRawDegrees(turretSensor1);
        }
    }

    /**
     * Atualiza a leitura dos sensores analógicos e aplica a potência PD + kS + kFF nos 2 servos.
     *
     * @param dt tempo decorrido desde o último ciclo em segundos
     */
    public void update(double dt) {
        updateAngleFromSensors();

        double error = targetAngleDeg - currentAngleDeg;
        double power = 0.0;

        // Só aciona os servos se o erro sair da deadband ou se o robô estiver girando rápido
        if (Math.abs(error) > TURRET_DEADBAND_DEG || Math.abs(targetAngularVelDegPerSec) > 2.0) {
            double derivative = (dt > 0) ? (error - lastError) / dt : 0.0;
            double ks = Math.abs(error) > TURRET_DEADBAND_DEG ? Math.signum(error) * TURRET_KS : 0.0;

            power = (TURRET_KP * error)
                    + (TURRET_KD * derivative)
                    + ks
                    + (TURRET_KFF_VEL * targetAngularVelDegPerSec);
            power = Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, power));
        }

        lastError = error;
        lastPower = power;

        servoTurret1.setPower(power);
        servoTurret2.setPower(power);
    }

    /**
     * Para imediatamente os dois servos contínuos da turret.
     */
    public void stop() {
        lastPower = 0.0;
        targetAngularVelDegPerSec = 0.0;
        servoTurret1.setPower(0);
        servoTurret2.setPower(0);
    }

    /**
     * Calcula o deslocamento angular contínuo (unwrapping) a partir das portas analógicas 0 e 1.
     */
    private void updateAngleFromSensors() {
        double raw0 = readRawDegrees(turretSensor0);
        double raw1 = turretSensor1 != null ? readRawDegrees(turretSensor1) : raw0;

        if (firstRead) {
            lastRawDeg0 = raw0;
            lastRawDeg1 = raw1;
            firstRead = false;
            return;
        }

        double delta0 = unwrapDelta(raw0 - lastRawDeg0);
        double delta1 = turretSensor1 != null ? unwrapDelta(raw1 - lastRawDeg1) : delta0;

        lastRawDeg0 = raw0;
        lastRawDeg1 = raw1;

        double chosenDelta;
        if (ANALOG_FEEDBACK_MODE == 1 || turretSensor1 == null) {
            chosenDelta = delta0;
        } else if (ANALOG_FEEDBACK_MODE == 2) {
            chosenDelta = delta1;
        } else {
            // Média entre os dois sensores analógicos reduz ruído elétrico
            chosenDelta = 0.5 * (delta0 + delta1);
        }

        if (TURRET_GEAR_RATIO != 0) {
            currentAngleDeg += (chosenDelta * TURRET_INVERT_FEEDBACK) / TURRET_GEAR_RATIO;
        }
    }

    /**
     * Converte a tensão analógica (0V a 3.3V) para graus (0° a 360°).
     */
    private double readRawDegrees(AnalogInput sensor) {
        double voltage = sensor.getVoltage();
        return (voltage / TURRET_ANALOG_MAX_V) * 360.0;
    }

    /**
     * Corrige saltos de envoltória quando o sensor cruza a fronteira 360° <-> 0°.
     */
    private static double unwrapDelta(double delta) {
        if (delta > 180.0) delta -= 360.0;
        else if (delta < -180.0) delta += 360.0;
        return delta;
    }

    /**
     * Normaliza qualquer ângulo para a faixa [-180°, +180°].
     */
    private static double wrap180(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }

    public double getCurrentAngleDeg() { return currentAngleDeg; }
    public double getTargetAngleDeg() { return targetAngleDeg; }
    public double getErrorDeg() { return targetAngleDeg - currentAngleDeg; }
    public double getPower() { return lastPower; }
    public boolean hasDualSensors() { return turretSensor1 != null; }
    public boolean isAligned(double toleranceDeg) { return Math.abs(getErrorDeg()) <= toleranceDeg; }
}
