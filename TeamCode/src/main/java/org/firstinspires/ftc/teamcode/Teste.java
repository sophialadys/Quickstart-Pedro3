package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp
public class Teste extends OpMode {

    // ===== Campos editáveis no Dashboard =====
    public static double RPM_STEP = 100;      // passo do R1/L1
    public static double FINE_STEP = 50;      // passo do D-pad cima/baixo
    public static double MAX_RPM = 3000;      // limite de segurança

    public static double kF = 0.000167;       // feedforward (~1 / RPM máximo do motor)
    public static double kP = 0.0002;         // proporcional
    public static double kI = 0.0001;         // integral
    public static double kD = 0.0;            // derivativo
    public static double I_MAX = 0.2;         // limite da parte integral (potência 0 a 1)

    public static double INTAKE_POWER = 1.0;  // potência do intake (use negativo para inverter)
    // =========================================

    private DcMotorEx shooter1;
    private DcMotorEx shooter2;

    private DcMotorEx intake;

    private double targetRPM = 0;

    private boolean lastR1 = false;
    private boolean lastL1 = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastX = false;
    private boolean lastR2 = false;
    private boolean girando = false;

    private final ElapsedTime timer = new ElapsedTime();

    private double integral1 = 0, integral2 = 0;
    private double lastError1 = 0, lastError2 = 0;

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter1 = hardwareMap.get(DcMotorEx.class, "shooter1");
        shooter2 = hardwareMap.get(DcMotorEx.class, "shooter2");
        intake = hardwareMap.get(DcMotorEx.class, "intake");

        shooter1.setDirection(DcMotor.Direction.FORWARD);
        shooter2.setDirection(DcMotor.Direction.REVERSE);
        intake.setDirection(DcMotor.Direction.REVERSE);

        shooter1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter2.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        shooter1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooter1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter2.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        telemetry.addLine("Shooter e intake inicializados!");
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

        // R1: aumenta
        if (gamepad1.right_bumper && !lastR1) {
            targetRPM += RPM_STEP;
        }

        // L1: diminui
        if (gamepad1.left_bumper && !lastL1) {
            targetRPM -= RPM_STEP;
        }

        // D-pad: ajuste fino
        if (gamepad1.dpad_up && !lastUp) {
            targetRPM += FINE_STEP;
        }
        if (gamepad1.dpad_down && !lastDown) {
            targetRPM -= FINE_STEP;
        }

        // X: zera e desliga
        if (gamepad1.x && !lastX) {
            targetRPM = 0;
            girando = false;
        }

        // R2: liga/desliga
        boolean r2 = gamepad1.right_trigger > 0.5;
        if (r2 && !lastR2) {
            girando = !girando;
        }

        lastR1 = gamepad1.right_bumper;
        lastL1 = gamepad1.left_bumper;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastX = gamepad1.x;
        lastR2 = r2;

        // Intake: gira enquanto segura o L2
        boolean intakeAtivo = gamepad1.left_trigger > 0.5;
        intake.setPower(intakeAtivo ? INTAKE_POWER : 0);

        // Limites
        targetRPM = Math.max(0, Math.min(MAX_RPM, targetRPM));

        double rpmComandado = girando ? targetRPM : 0;

        double ticksPerRev1 = shooter1.getMotorType().getTicksPerRev();
        double ticksPerRev2 = shooter2.getMotorType().getTicksPerRev();

        double rpm1 = shooter1.getVelocity() / ticksPerRev1 * 60.0;
        double rpm2 = shooter2.getVelocity() / ticksPerRev2 * 60.0;

        double power1 = 0;
        double power2 = 0;

        if (girando && rpmComandado > 0) {

            double error1 = rpmComandado - rpm1;
            integral1 = clampIntegral(integral1 + error1 * dt);
            double derivative1 = (error1 - lastError1) / dt;
            lastError1 = error1;
            power1 = kF * rpmComandado + kP * error1 + kI * integral1 + kD * derivative1;

            double error2 = rpmComandado - rpm2;
            integral2 = clampIntegral(integral2 + error2 * dt);
            double derivative2 = (error2 - lastError2) / dt;
            lastError2 = error2;
            power2 = kF * rpmComandado + kP * error2 + kI * integral2 + kD * derivative2;

        } else {
            integral1 = 0;
            integral2 = 0;
            lastError1 = 0;
            lastError2 = 0;
        }

        power1 = Math.max(0, Math.min(1, power1));
        power2 = Math.max(0, Math.min(1, power2));

        shooter1.setPower(power1);
        shooter2.setPower(power2);

        telemetry.addData("Ligado (R2)", girando);
        telemetry.addData("Intake (L2)", intakeAtivo);
        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Comandado RPM", rpmComandado);
        telemetry.addData("Shooter 1 RPM", rpm1);
        telemetry.addData("Shooter 2 RPM", rpm2);
        telemetry.addData("Erro 1", rpmComandado - rpm1);
        telemetry.addData("Erro 2", rpmComandado - rpm2);
        telemetry.addData("Power 1", power1);
        telemetry.addData("Power 2", power2);
        telemetry.update();
    }

    private double clampIntegral(double integral) {
        if (kI == 0) return 0;
        double max = I_MAX / kI;
        return Math.max(-max, Math.min(max, integral));
    }

    @Override
    public void stop() {
        shooter1.setPower(0);
        shooter2.setPower(0);
        intake.setPower(0);
    }
}