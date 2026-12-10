package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.List;

@Config
@TeleOp
public class Teste extends OpMode {

    // ===== Campos editáveis no Dashboard (Drive Mecanum) =====
    public static double DRIVE_SPEED = 1.0;   // multiplicador de velocidade da base (0.0 a 1.0)

    // ===== Campos editáveis no Dashboard (Trava & Sequência de Disparo) =====
    public static double TRAVA_TRAVADA = 1.0;       // posição do servo travado (0.0 a 1.0)
    public static double TRAVA_LIBERADA = 0.5;      // posição do servo liberado (0.0 a 1.0)
    public static double TEMPO_SEQUENCIA_SEG = 1.5; // tempo total da sequência (em segundos)

    // ===== Campos editáveis no Dashboard (Shooter & Intake) =====
    public static double SHOOTER_TICKS_PER_REV = 28.0; // 28.0 = motor Bare 6000 RPM (goBILDA / REV)
    public static double SHOOTER_GEAR_RATIO = 1.0;     // Multiplicador se houver polia/engrenagem externa

    public static double RPM_STEP = 250;      // passo do R1/L1
    public static double FINE_STEP = 50;      // passo do D-pad cima/baixo
    public static double MAX_RPM = 5400;      // limite de segurança

    public static double RPM_FILTER_ALPHA = 0.25;
    public static double MAX_POWER_DROP_BELOW_FF = 0.15;

    public static double kF = 0.000185;
    public static double kP = 0.0004;
    public static double kI = 0.0002;
    public static double kD = 0.0;
    public static double I_MAX = 0.15;
    public static double I_ZONE = 400.0;

    public static double INTAKE_POWER = 1.0;  // potência do intake (use negativo para inverter)

    // ===== Campos editáveis no Dashboard (Turret) =====
    public static String TURRET_ANALOG_NAME = "turretEncoder";
    public static double TURRET_STEP_DEG = 45.0;
    public static double TURRET_ANALOG_MAX_V = 3.3;
    public static double TURRET_GEAR_RATIO = 1.0;
    public static double TURRET_KP = 0.025;
    public static double TURRET_KD = 0.001;
    public static double TURRET_MAX_POWER = 1.0;
    public static double TURRET_DEADBAND_DEG = 1.0;
    public static double TURRET_INVERT_FEEDBACK = -1.0;
    // ===========================================================

    // Motores da base Mecanum
    private DcMotorEx fd; // Frente Direita
    private DcMotorEx td; // Trás Direita
    private DcMotorEx te; // Trás Esquerda
    private DcMotorEx fe; // Frente Esquerda

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;
    private DcMotorEx intake;

    private Servo servoTrava;

    private CRServo servoTurret1;
    private CRServo servoTurret2;
    private AnalogInput turretSensor;

    private double targetRPM = 0;
    private double filteredRpm1 = 0;
    private double filteredRpm2 = 0;

    // Variáveis de controle de ângulo da Turret
    private double targetTurretAngle = 0;
    private double currentTurretAngle = 0;
    private double lastSensorDeg = 0;
    private double lastTurretError = 0;
    private boolean firstSensorRead = true;

    // Variáveis da sequência de disparo (Intake + Trava)
    private boolean sequenciaAtiva = false;
    private final ElapsedTime sequenciaTimer = new ElapsedTime();

    private boolean lastR1 = false;
    private boolean lastL1 = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;
    private boolean lastX = false;
    private boolean lastR2 = false;
    private boolean lastA = false;
    private boolean girando = false;

    private final ElapsedTime timer = new ElapsedTime();

    private double integral1 = 0, integral2 = 0;
    private double lastError1 = 0, lastError2 = 0;

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Inicialização dos motores Mecanum
        fd = hardwareMap.get(DcMotorEx.class, "fd");
        td = hardwareMap.get(DcMotorEx.class, "td");
        te = hardwareMap.get(DcMotorEx.class, "te");
        fe = hardwareMap.get(DcMotorEx.class, "fe");

        fe.setDirection(DcMotor.Direction.REVERSE);
        te.setDirection(DcMotor.Direction.REVERSE);
        fd.setDirection(DcMotor.Direction.FORWARD);
        td.setDirection(DcMotor.Direction.FORWARD);

        fe.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        te.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        fd.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        td.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        fe.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        te.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        fd.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        td.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        // Servo de posição da trava do shooter
        servoTrava = hardwareMap.get(Servo.class, "servoTrava");
        servoTrava.setPosition(TRAVA_TRAVADA);

        // Inicialização dos Servos Contínuos da Turret e Sensor Analógico
        servoTurret1 = hardwareMap.get(CRServo.class, "servoTurret1");
        servoTurret2 = hardwareMap.get(CRServo.class, "servoTurret2");
        turretSensor = hardwareMap.get(AnalogInput.class, TURRET_ANALOG_NAME);

        servoTurret1.setDirection(DcMotorSimple.Direction.FORWARD);
        servoTurret2.setDirection(DcMotorSimple.Direction.FORWARD);

        shooter1.setDirection(DcMotor.Direction.REVERSE);
        shooter2.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.REVERSE);

        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        lastSensorDeg = getRawSensorDegrees();
        currentTurretAngle = 0;
        targetTurretAngle = 0;
        firstSensorRead = false;

        telemetry.addLine("Base Mecanum, shooter, trava, intake e turret inicializados!");
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void loop() {

        double dt = timer.seconds();
        timer.reset();
        if (dt <= 0 || dt > 0.5) dt = 0.02;

        // ===== Controle Mecanum com Deadzone =====
        double y = Math.abs(gamepad1.left_stick_y) > 0.08 ? -gamepad1.left_stick_y : 0.0;
        double x = Math.abs(gamepad1.left_stick_x) > 0.08 ? -gamepad1.left_stick_x * 1.1 : 0.0;
        double rx = Math.abs(gamepad1.right_stick_x) > 0.08 ? gamepad1.right_stick_x : 0.0;

        double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1.0);
        double powerFE = ((y + x + rx) / denominator) * DRIVE_SPEED;
        double powerTE = ((y - x + rx) / denominator) * DRIVE_SPEED;
        double powerFD = ((y - x - rx) / denominator) * DRIVE_SPEED;
        double powerTD = ((y + x - rx) / denominator) * DRIVE_SPEED;

        fe.setPower(powerFE);
        te.setPower(powerTE);
        fd.setPower(powerFD);
        td.setPower(powerTD);

        // R1 / L1: ajusta RPM
        if (gamepad1.right_bumper && !lastR1) {
            targetRPM += RPM_STEP;
        }
        if (gamepad1.left_bumper && !lastL1) {
            targetRPM -= RPM_STEP;
        }

        // D-pad Cima/Baixo: ajuste fino do RPM
        if (gamepad1.dpad_up && !lastUp) {
            targetRPM += FINE_STEP;
        }
        if (gamepad1.dpad_down && !lastDown) {
            targetRPM -= FINE_STEP;
        }

        // D-pad Direita/Esquerda: Turret
        if (gamepad1.dpad_right && !lastRight) {
            targetTurretAngle += TURRET_STEP_DEG;
        }
        if (gamepad1.dpad_left && !lastLeft) {
            targetTurretAngle -= TURRET_STEP_DEG;
        }

        // X: zera e desliga shooter + cancela sequência
        if (gamepad1.x && !lastX) {
            targetRPM = 0;
            girando = false;
            sequenciaAtiva = false;
        }

        // R2: liga/desliga shooter
        boolean r2 = gamepad1.right_trigger > 0.5;
        if (r2 && !lastR2) {
            girando = !girando;
        }

        // Botão A: inicia a sequência (libera trava -> espera 0.4s -> liga intake -> trava + desliga intake)
        boolean a = gamepad1.a;
        if (a && !lastA && !sequenciaAtiva) {
            sequenciaAtiva = true;
            sequenciaTimer.reset();
        }

        lastR1 = gamepad1.right_bumper;
        lastL1 = gamepad1.left_bumper;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;
        lastX = gamepad1.x;
        lastR2 = r2;
        lastA = a;

        // ===== Sequência de Disparo (Botão A) & Intake Manual (L2) =====
        boolean l2 = gamepad1.left_trigger > 0.5;

        if (sequenciaAtiva) {
            if (sequenciaTimer.seconds() < TEMPO_SEQUENCIA_SEG) {
                servoTrava.setPosition(TRAVA_LIBERADA);
                if (sequenciaTimer.seconds() > 0.5) {
                    intake.setPower(INTAKE_POWER);
                } else {
                    intake.setPower(0);
                }
            } else {
                intake.setPower(0);
                servoTrava.setPosition(TRAVA_TRAVADA);
                sequenciaAtiva = false;
            }
        } else {
            intake.setPower(l2 ? INTAKE_POWER : 0);
            servoTrava.setPosition(TRAVA_TRAVADA);
        }

        // ===== Controle da Turret =====
        updateTurretAngle();

        double turretError = targetTurretAngle - currentTurretAngle;
        double turretPower = 0;

        if (Math.abs(turretError) > TURRET_DEADBAND_DEG) {
            double turretDerivative = (turretError - lastTurretError) / dt;
            turretPower = (TURRET_KP * turretError) + (TURRET_KD * turretDerivative);
            turretPower = Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, turretPower));
        }
        lastTurretError = turretError;

        servoTurret1.setPower(turretPower);
        servoTurret2.setPower(turretPower);

        // ===== Controle do Shooter =====
        targetRPM = Math.max(0, Math.min(MAX_RPM, targetRPM));
        double rpmComandado = girando ? targetRPM : 0;

        double rawRpm1 = (Math.abs(shooter1.getVelocity()) / SHOOTER_TICKS_PER_REV) * 60.0 * SHOOTER_GEAR_RATIO;
        double rawRpm2 = (Math.abs(shooter2.getVelocity()) / SHOOTER_TICKS_PER_REV) * 60.0 * SHOOTER_GEAR_RATIO;

        double alpha = Math.max(0.05, Math.min(1.0, RPM_FILTER_ALPHA));
        filteredRpm1 = (alpha * rawRpm1) + ((1.0 - alpha) * filteredRpm1);
        filteredRpm2 = (alpha * rawRpm2) + ((1.0 - alpha) * filteredRpm2);

        double power1 = 0;
        double power2 = 0;

        if (girando && rpmComandado > 0) {

            double ff = kF * rpmComandado;

            double error1 = rpmComandado - filteredRpm1;
            if (Math.abs(error1) < I_ZONE) {
                integral1 = clampIntegral(integral1 + error1 * dt);
            } else {
                integral1 = 0;
            }
            double derivative1 = (error1 - lastError1) / dt;
            lastError1 = error1;
            power1 = ff + (kP * error1) + (kI * integral1) + (kD * derivative1);

            double error2 = rpmComandado - filteredRpm2;
            if (Math.abs(error2) < I_ZONE) {
                integral2 = clampIntegral(integral2 + error2 * dt);
            } else {
                integral2 = 0;
            }
            double derivative2 = (error2 - lastError2) / dt;
            lastError2 = error2;
            power2 = ff + (kP * error2) + (kI * integral2) + (kD * derivative2);

            double minRunningPower = Math.max(0.0, ff - MAX_POWER_DROP_BELOW_FF);
            power1 = Math.max(minRunningPower, Math.min(1.0, power1));
            power2 = Math.max(minRunningPower, Math.min(1.0, power2));

        } else {
            integral1 = 0;
            integral2 = 0;
            lastError1 = 0;
            lastError2 = 0;
            power1 = 0;
            power2 = 0;
        }

        shooter1.setPower(power1);
        shooter2.setPower(power2);

        // ===== Telemetria =====
        telemetry.addData("Drive (FE/TE/FD/TD)", "%.2f / %.2f / %.2f / %.2f", powerFE, powerTE, powerFD, powerTD);
        telemetry.addData("Sequência Disparo (A)", sequenciaAtiva ? "LIBERADA" : "TRAVADA");
        telemetry.addData("Intake Manual (L2)", l2);
        telemetry.addData("Ligado (R2)", girando);
        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Shooter 1 RPM", "%.0f (Bruto: %.0f)", filteredRpm1, rawRpm1);
        telemetry.addData("Shooter 2 RPM", "%.0f (Bruto: %.0f)", filteredRpm2, rawRpm2);
        telemetry.addData("Power 1 / 2", "%.2f / %.2f", power1, power2);
        telemetry.addLine("--- TURRET ---");
        telemetry.addData("Turret Target (graus)", targetTurretAngle);
        telemetry.addData("Turret Atual (graus)", currentTurretAngle);
        telemetry.addData("Turret Power", turretPower);
        telemetry.update();
    }

    private double getRawSensorDegrees() {
        double voltage = turretSensor.getVoltage();
        return (voltage / TURRET_ANALOG_MAX_V) * 360.0;
    }

    private void updateTurretAngle() {
        double rawDeg = getRawSensorDegrees();
        if (firstSensorRead) {
            lastSensorDeg = rawDeg;
            firstSensorRead = false;
            return;
        }

        double delta = rawDeg - lastSensorDeg;

        if (delta > 180.0) {
            delta -= 360.0;
        } else if (delta < -180.0) {
            delta += 360.0;
        }

        lastSensorDeg = rawDeg;

        if (TURRET_GEAR_RATIO != 0) {
            currentTurretAngle += (delta * TURRET_INVERT_FEEDBACK) / TURRET_GEAR_RATIO;
        }
    }

    private double clampIntegral(double integral) {
        if (kI == 0) return 0;
        double max = I_MAX / kI;
        return Math.max(-max, Math.min(max, integral));
    }

    @Override
    public void stop() {
        fe.setPower(0);
        te.setPower(0);
        fd.setPower(0);
        td.setPower(0);
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake.setPower(0);
        servoTrava.setPosition(TRAVA_TRAVADA);
        servoTurret1.setPower(0);
        servoTurret2.setPower(0);
    }
}