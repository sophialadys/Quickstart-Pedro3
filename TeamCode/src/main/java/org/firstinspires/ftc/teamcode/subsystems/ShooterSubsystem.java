package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/**
 * Subsistema do Shooter com 2 motores goBILDA e 1 servo de trava.
 * Usa exatamente as instâncias e ganhos base de Teste.java:
 * - "shooter1" e "shooter2" (DcMotorEx)
 * - "servoTrava" (Servo)
 *
 * Inclui controle PIDF independente para cada motor, filtro passa-baixa (EMA) no RPM
 * e compensação automática pela tensão da bateria.
 */
@Config
public class ShooterSubsystem {

    // Posições do servo que trava/libera a entrada do projétil no shooter
    public static double TRAVA_TRAVADA = 1.0;
    public static double TRAVA_LIBERADA = 0.5;

    // Características do encoder e transmissão do flywheel
    public static double SHOOTER_TICKS_PER_REV = 28.0; // Motor goBILDA bare 6000 RPM
    public static double SHOOTER_GEAR_RATIO = 1.0;

    // Passos de ajuste manual e limites de RPM
    public static double RPM_STEP = 250.0;
    public static double FINE_STEP = 50.0;
    public static double MAX_RPM = 5400.0;
    public static double RPM_READY_TOLERANCE = 150.0; // Margem para considerar o shooter pronto para disparo

    // Filtro passa-baixa (suaviza ruído na leitura de velocidade) e piso mínimo abaixo do feedforward
    public static double RPM_FILTER_ALPHA = 0.25;
    public static double MAX_POWER_DROP_BELOW_FF = 0.15;

    // Ganhos PIDF calibrados em Teste.java
    public static double kF = 0.000185;
    public static double kP = 0.0004;
    public static double kI = 0.0002;
    public static double kD = 0.0;
    public static double I_MAX = 0.15;   // Contribuição máxima permitida ao termo integral
    public static double I_ZONE = 400.0; // Só acumula integral quando o erro está dentro desta faixa (anti-windup)

    // Compensação de bateria: mantém o feedforward estável mesmo quando a tensão cai ao longo da partida
    public static boolean ENABLE_VOLTAGE_COMPENSATION = true;
    public static double TENSAO_NOMINAL = 13.0;

    private final DcMotorEx shooter1;
    private final DcMotorEx shooter2;
    private final Servo servoTrava;
    private final VoltageSensor voltageSensor;

    private double targetRPM = 0.0;
    private boolean enabled = false;
    private boolean locked = true;

    private double rawRpm1 = 0.0, rawRpm2 = 0.0;
    private double filteredRpm1 = 0.0, filteredRpm2 = 0.0;
    private double power1 = 0.0, power2 = 0.0;

    private double integral1 = 0.0, integral2 = 0.0;
    private double lastError1 = 0.0, lastError2 = 0.0;

    public ShooterSubsystem(HardwareMap hardwareMap) {
        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        servoTrava = hardwareMap.get(Servo.class, "servoTrava");
        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Motores em direções opostas para girar o flywheel no mesmo sentido físico
        shooter1.setDirection(DcMotor.Direction.REVERSE);
        shooter2.setDirection(DcMotor.Direction.FORWARD);

        // Reseta encoders e usa RUN_WITHOUT_ENCODER para aplicar nosso próprio PIDF em software
        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // FLOAT evita trancos bruscos nos rolamentos quando o shooter é desligado
        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        lock();
    }

    /**
     * Define o RPM alvo dentro dos limites de segurança [0, MAX_RPM].
     */
    public void setTargetRPM(double rpm) {
        targetRPM = Math.max(0.0, Math.min(MAX_RPM, rpm));
    }

    /**
     * Ajusta o RPM alvo incrementalmente (usado no modo manual).
     */
    public void adjustTargetRPM(double delta) {
        setTargetRPM(targetRPM + delta);
    }

    public void setEnabled(boolean enabled) {
        this.enabled = enabled;
    }

    public void toggle() {
        this.enabled = !this.enabled;
    }

    /**
     * Fecha o servo da trava para segurar o projétil antes do disparo.
     */
    public void lock() {
        locked = true;
        servoTrava.setPosition(TRAVA_TRAVADA);
    }

    /**
     * Abre o servo da trava para permitir a passagem do projétil ao flywheel.
     */
    public void unlock() {
        locked = false;
        servoTrava.setPosition(TRAVA_LIBERADA);
    }

    /**
     * Atualiza a leitura de RPM dos 2 motores e calcula a potência PIDF a cada ciclo.
     *
     * @param dt tempo decorrido desde o último ciclo em segundos
     */
    public void update(double dt) {
        double rpmComandado = enabled ? targetRPM : 0.0;

        // Converte ticks/s do encoder em RPM real considerando a redução externa
        rawRpm1 = (Math.abs(shooter1.getVelocity()) / SHOOTER_TICKS_PER_REV) * 60.0 * SHOOTER_GEAR_RATIO;
        rawRpm2 = (Math.abs(shooter2.getVelocity()) / SHOOTER_TICKS_PER_REV) * 60.0 * SHOOTER_GEAR_RATIO;

        // Filtro exponencial (EMA) para suavizar oscilações de leitura
        double alpha = Math.max(0.05, Math.min(1.0, RPM_FILTER_ALPHA));
        filteredRpm1 = (alpha * rawRpm1) + ((1.0 - alpha) * filteredRpm1);
        filteredRpm2 = (alpha * rawRpm2) + ((1.0 - alpha) * filteredRpm2);

        if (enabled && rpmComandado > 0) {
            // Escala o feedforward pela tensão atual da bateria
            double voltageScale = 1.0;
            if (ENABLE_VOLTAGE_COMPENSATION) {
                double batteryV = voltageSensor.getVoltage();
                if (batteryV > 6.0) {
                    voltageScale = TENSAO_NOMINAL / batteryV;
                }
            }
            double ff = kF * rpmComandado * voltageScale;

            // PIDF do Motor 1
            double error1 = rpmComandado - filteredRpm1;
            integral1 = Math.abs(error1) < I_ZONE ? clampIntegral(integral1 + error1 * dt) : 0.0;
            double deriv1 = (dt > 0) ? (error1 - lastError1) / dt : 0.0;
            lastError1 = error1;
            power1 = ff + (kP * error1) + (kI * integral1) + (kD * deriv1);

            // PIDF do Motor 2
            double error2 = rpmComandado - filteredRpm2;
            integral2 = Math.abs(error2) < I_ZONE ? clampIntegral(integral2 + error2 * dt) : 0.0;
            double deriv2 = (dt > 0) ? (error2 - lastError2) / dt : 0.0;
            lastError2 = error2;
            power2 = ff + (kP * error2) + (kI * integral2) + (kD * deriv2);

            // Impede que o PID reduza demais a potência abaixo do feedforward durante recuperações rápidas
            double minRunningPower = Math.max(0.0, ff - MAX_POWER_DROP_BELOW_FF);
            power1 = Math.max(minRunningPower, Math.min(1.0, power1));
            power2 = Math.max(minRunningPower, Math.min(1.0, power2));
        } else {
            // Limpa acumuladores quando desligado para evitar tranco ao religar
            integral1 = 0.0;
            integral2 = 0.0;
            lastError1 = 0.0;
            lastError2 = 0.0;
            power1 = 0.0;
            power2 = 0.0;
        }

        shooter1.setPower(power1);
        shooter2.setPower(power2);
    }

    /**
     * Desliga os motores do shooter e fecha a trava.
     */
    public void stop() {
        enabled = false;
        power1 = 0.0;
        power2 = 0.0;
        shooter1.setPower(0);
        shooter2.setPower(0);
        lock();
    }

    /**
     * Limita o termo integral para que (kI * integral) nunca ultrapasse I_MAX.
     */
    private double clampIntegral(double integral) {
        if (kI == 0) return 0.0;
        double max = I_MAX / kI;
        return Math.max(-max, Math.min(max, integral));
    }

    /**
     * Retorna true se o shooter está ligado e a média de RPM está dentro da tolerância.
     */
    public boolean isAtTargetRPM() {
        if (!enabled || targetRPM <= 0) return false;
        double avgRpm = 0.5 * (filteredRpm1 + filteredRpm2);
        return Math.abs(targetRPM - avgRpm) <= RPM_READY_TOLERANCE;
    }

    public double getTargetRPM() { return targetRPM; }
    public double getFilteredRpm1() { return filteredRpm1; }
    public double getFilteredRpm2() { return filteredRpm2; }
    public double getRawRpm1() { return rawRpm1; }
    public double getRawRpm2() { return rawRpm2; }
    public double getPower1() { return power1; }
    public double getPower2() { return power2; }
    public boolean isEnabled() { return enabled; }
    public boolean isLocked() { return locked; }
}
